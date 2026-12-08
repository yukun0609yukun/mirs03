"""アーム橋渡しノード arm_serial_node(Jetson と Arduino Uno, arm_unified ファーム, プロトコル v2。v1のUnoとも互換)。

- 購読 /nokosahen/arm/command (String JSON): start/stop/speed/jog/dirinv/save/load/defaults/altpause/home/goto/mode(左右はtargetで指定)
- 購読 /nokosahen/soft_estop (Bool): True で直ちに STOP を送る(解除しても自動再開しない)
- 発行 /nokosahen/arm/state (String JSON, transient_local depth1): Unoの状態行を解釈したもの

通信ロジックは ArmBridge(rclpy不要・シリアルは opener で差し替え可能)にまとめ、
ArmSerialNode はROSとの薄い接続だけ。シリアルの読み書きは専用スレッド、ROSコールバックは
書き込みロックを短く取るだけ。pyserial は使うときだけ import する。
"""
from __future__ import annotations

import json
import threading
import time
from typing import Callable, Optional

from nokosahen_core import arm_protocol as P

try:  # rclpy が無い環境(テスト・PC)でも ArmBridge は使えるようにする
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
    from std_msgs.msg import Bool, String
except ImportError:  # pragma: no cover
    rclpy = None
    Node = object


def default_opener(port: str, baud: int):
    """pyserial でポートを開く。pyserial が無ければ明確な RuntimeError。"""
    try:
        import serial  # type: ignore
    except ImportError as exc:
        raise RuntimeError("pyserial が未インストールです(pip install pyserial / apt install python3-serial)") from exc
    return serial.Serial(port, baud, timeout=0.1, write_timeout=0.5)


class ArmBridge:
    """シリアル接続・再接続・ハートビート・コマンド送信・状態保持。スレッド安全。"""

    def __init__(self, opener: Callable = default_opener, port: str = "/dev/ttyACM0", baud: int = 115200,
                 watchdog_ms: int = 1500, heartbeat_hz: float = 2.0, reconnect_sec: float = 2.0,
                 handshake_sec: float = 4.0, enabled: bool = True,
                 clock: Callable[[], float] = time.time, mono: Callable[[], float] = time.monotonic,
                 log: Optional[Callable[[str, str], None]] = None):
        self.opener = opener
        self.port, self.baud = port, baud
        self.watchdog_ms = int(watchdog_ms)
        self.hb_period = 1.0 / heartbeat_hz if heartbeat_hz and heartbeat_hz > 0 else 0.0
        self.reconnect_sec = float(reconnect_sec)
        self.handshake_sec = float(handshake_sec)
        self.enabled = enabled
        self.clock, self.mono = clock, mono
        self._log = log or (lambda level, msg: None)
        self._ser = None
        self._wlock = threading.Lock()   # 書き込みの直列化
        self._slock = threading.Lock()   # 状態の保護
        self._rxbuf = b""
        self._discard = False
        self._next_connect = 0.0
        self._last_hb = 0.0
        self._warned_open = ""
        self.connected = False
        self.st: dict = {}
        self.last_response = ""
        self.last_event = ""
        self.proto = 1   # PONG/BOOT の proto=N。不明なら 1

    def log(self, level: str, msg: str):
        self._log(level, msg)

    # ---- 書き込み ----
    def send_line(self, line: str) -> bool:
        if not line.endswith("\n"):
            line += "\n"
        with self._wlock:
            ser = self._ser
            if ser is None:
                return False
            try:
                ser.write(line.encode("ascii", errors="ignore"))
                return True
            except Exception as exc:  # noqa: BLE001
                self.log("warn", f"シリアル書き込み失敗: {exc}")
                self._drop(ser)
                return False

    def _drop(self, ser):
        """切断扱いにして再接続を予約する。"""
        with self._slock:
            if self._ser is ser:
                self._ser = None
            self.connected = False
        try:
            ser.close()
        except Exception:  # noqa: BLE001
            pass
        self._next_connect = self.mono() + self.reconnect_sec

    # ---- ROSからの入口 ----
    def handle_command_json(self, text: str):
        """/nokosahen/arm/command の文字列を処理。(送ったか, 理由) を返す。"""
        try:
            cmd = json.loads(text)
        except (ValueError, TypeError):
            self.log("warn", "arm command: 不正なJSONを拒否")
            return False, "invalid json"
        return self.handle_command(cmd)

    def handle_command(self, cmd):
        reason = P.validate_command(cmd)
        if reason:
            self.log("warn", f"arm command を拒否: {reason}: {cmd!r}")
            return False, reason
        line = P.build_command(cmd)
        if line is None:  # 通常ここには来ない
            return False, "build failed"
        if not self.send_line(line):
            if cmd.get("cmd") != "stop":
                self.log("warn", f"未接続のため {line.strip()} を送れません")
            return False, "not connected"
        return True, line.strip()

    def emergency_stop(self) -> bool:
        return self.send_line("STOP ALL\n")

    # ---- 接続 ----
    def _connect(self):
        try:
            ser = self.opener(self.port, self.baud)
        except Exception as exc:  # noqa: BLE001
            msg = str(exc)
            if msg != self._warned_open:  # 同じエラーを毎回出さない
                self.log("error" if isinstance(exc, RuntimeError) else "warn",
                         f"シリアルを開けません({self.port}): {msg}")
                self._warned_open = msg
            self._next_connect = self.mono() + self.reconnect_sec
            return
        with self._slock:
            self._ser = ser
            self._rxbuf, self._discard = b"", False
        # Unoは接続でリセットされることがあるので、BOOT/PONG が返るまで PING を繰り返す
        t_end = self.mono() + self.handshake_sec
        ok = False
        next_ping = 0.0
        while self.mono() < t_end and self._ser is ser:
            if self.mono() >= next_ping:
                self.send_line("PING\n")
                next_ping = self.mono() + 1.0
            for kind, line in self._read_lines():
                if kind in ("PONG", "BOOT"):
                    ok = True
                self._on_line(kind, line, handshake=True)
            if ok:
                break
        if not ok:
            if self._ser is ser:
                self.log("warn", "Unoから BOOT/PONG が返りません。再接続します")
                self._drop(ser)
            return
        self._warned_open = ""
        with self._slock:
            self.connected = True
        self.log("info", f"Unoに接続しました({self.port})")
        self._after_connect()

    def _after_connect(self):
        self.send_line(f"WDOG {self.watchdog_ms}\n")
        self.send_line("STATUS\n")
        self._last_hb = self.mono()

    # ---- 受信 ----
    def _read_lines(self):
        ser = self._ser
        if ser is None:
            return []
        try:
            data = ser.read(1024)  # v2のST行は約330バイトあるので256では1回で読み切れない
        except Exception as exc:  # noqa: BLE001
            self.log("warn", f"シリアル読み取り失敗: {exc}")
            self._drop(ser)
            return []
        out = []
        if not data:
            return out
        self._rxbuf += data
        while b"\n" in self._rxbuf:
            raw, self._rxbuf = self._rxbuf.split(b"\n", 1)
            if self._discard:       # 長すぎた行の残り
                self._discard = False
                continue
            line = raw.decode("ascii", errors="replace").strip()
            if len(line) > P.MAX_LINE or not line:
                continue
            out.append((P.classify_line(line), line))
        if len(self._rxbuf) > P.MAX_LINE:  # 改行が来ないまま長い: 捨てる
            self._rxbuf = b""
            self._discard = True
        return out

    def _on_line(self, kind: str, line: str, handshake: bool = False):
        with self._slock:
            if kind in ("PONG", "BOOT"):
                n = P.parse_proto(line)
                if n is not None:
                    self.proto = n
            if kind == "ST":
                st = P.parse_status_line(line)
                if st is not None:
                    self.st.update(st)
            elif kind in ("OK", "ERR", "PONG"):
                self.last_response = line
            elif kind == "EVT":
                self.last_event = P.line_rest(line)
        if kind == "BOOT" and not handshake and self.connected:
            self.log("warn", "Unoが再起動しました。設定を再送します")
            self._after_connect()

    # ---- 1ステップ(スレッドから繰り返し呼ぶ) ----
    def step(self):
        if not self.enabled:
            time.sleep(0.1)
            return
        if self._ser is None:
            if self.mono() >= self._next_connect:
                self._connect()
            else:
                time.sleep(0.05)
            return
        for kind, line in self._read_lines():
            self._on_line(kind, line)
        if self.hb_period and self._ser is not None and self.mono() - self._last_hb >= self.hb_period:
            self._last_hb = self.mono()
            self.send_line("HB\n")

    # ---- 状態 ----
    def state_dict(self) -> dict:
        with self._slock:
            st = dict(self.st)
            return {
                "stamp": self.clock(),
                "connected": bool(self.connected),
                "fw": st.get("fw", "arm_unified"),
                "mode": st.get("mode", ""),
                "state": st.get("state", ""),
                "dir": st.get("dir", ""),
                "pwm": st.get("pwm", 0),
                "home": st.get("home", False),
                "far": st.get("far", False),
                "cnt": st.get("cnt", 0),
                "ang_deg": st.get("ang", 0.0),
                "homed": st.get("homed", False),
                "bounces": st.get("bounces", 0),
                "err": st.get("err", ""),
                "last_response": self.last_response,
                "last_event": self.last_event,
                "proto": self.proto,
                "run": st.get("run", "NONE"),
                "altcycles": st.get("altcycles", 0),
                "altpause": st.get("altpause", 0),
                "left": {
                    "state": st.get("state", ""), "dir": st.get("dir", ""), "pwm": st.get("pwm", 0),
                    "home": st.get("home", False), "far": st.get("far", False),
                    "bounces": st.get("bounces", 0), "err": st.get("err", ""),
                    "speed": st.get("lspeed", 0), "dirinv": st.get("ldirinv", False),
                },
                "right": {
                    "state": st.get("rstate", "IDLE"), "dir": st.get("rdir", "NONE"),
                    "pwm": st.get("rpwm", 0), "home": st.get("rhome", False),
                    "far": st.get("rfar", False), "bounces": st.get("rbounces", 0),
                    "err": st.get("rerr", "NONE"), "speed": st.get("rspeed", 0),
                    "dirinv": st.get("rdirinv", False),
                },
            }

    def shutdown(self):
        """終了時: 接続中なら STOP を送って(状態が不明でも害はない)閉じる。"""
        if self.connected:
            self.emergency_stop()
        ser = self._ser
        if ser is not None:
            self._drop(ser)


class ArmSerialNode(Node):  # type: ignore[misc]
    def __init__(self, opener: Callable = default_opener):
        super().__init__("arm_serial_node")
        d = self.declare_parameter
        # port は /dev/serial/by-id/usb-Arduino_...-if00 のような固定名を推奨(ttyACM番号は変わる)
        d("port", "/dev/ttyACM0")
        d("baud", 115200)
        d("watchdog_ms", 1500)
        d("heartbeat_hz", 2.0)
        d("state_publish_hz", 2.0)
        d("reconnect_sec", 2.0)
        d("enabled", True)

        def g(n):
            return self.get_parameter(n).value

        log = self.get_logger()

        # 【2026-11-20】rclpy は、1つの呼び出し箇所から、重大度の違うログを出すと
        # ValueError("Logger severity cannot be changed between calls.") で落ちる。
        # 重大度ごとに、別の呼び出し箇所にする(以前は lambda 1つで切り替えていて、警告を出した時点でノードが落ちた)。
        def _log_by_level(lv, m):
            if lv == "warn":
                log.warning(m)
            elif lv == "error":
                log.error(m)
            else:
                log.info(m)
        self.bridge = ArmBridge(
            opener=opener, port=str(g("port")), baud=int(g("baud")), watchdog_ms=int(g("watchdog_ms")),
            heartbeat_hz=float(g("heartbeat_hz")), reconnect_sec=float(g("reconnect_sec")),
            enabled=bool(g("enabled")), log=_log_by_level)
        qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=QoSReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(String, "/nokosahen/arm/state", qos)
        self.create_subscription(String, "/nokosahen/arm/command", self._on_command, 10)
        self.create_subscription(Bool, "/nokosahen/soft_estop", self._on_estop, 10)
        hz = max(1.0, float(g("state_publish_hz")))  # 1Hz以上
        self.create_timer(1.0 / hz, self._publish_state)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="arm_serial", daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                self.bridge.step()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"arm_serial スレッド例外: {exc}")
                time.sleep(0.5)

    def _on_command(self, msg):
        self.bridge.handle_command_json(msg.data)

    def _on_estop(self, msg):
        if msg.data:
            self.bridge.emergency_stop()

    def _publish_state(self):
        self.pub.publish(String(data=json.dumps(self.bridge.state_dict(), ensure_ascii=False)))

    def destroy_node(self):
        self._stop.set()
        try:
            self.bridge.shutdown()
        finally:
            super().destroy_node()


def main(args=None):
    if rclpy is None:
        raise SystemExit("rclpy が見つかりません(ROS 2 の環境を source してください)")
    rclpy.init(args=args)
    node = ArmSerialNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
