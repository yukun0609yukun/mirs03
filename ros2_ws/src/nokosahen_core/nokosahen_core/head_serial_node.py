"""頭(首)+腕の橋渡しノード head_serial_node(Jetson と Arduino Uno「主」、i2c_master_bridge ファーム)。

主のUnoは、1本のUSBシリアルで、頭(A=お辞儀、B=左右)と腕(左右、プロトコルv2)の両方を話す。
1つのポートを2つのノードで取り合えないので、このノードに集約した(arm_enabled=true が既定。
このとき arm_serial_node は同じポートで起動しない)。受信行は、先頭語で頭(AST/BST/GSTART…)と
腕(ST/PONG/OK/ERR/EVT/BOOT)に振り分ける。腕の部分は arm_protocol / ArmBridge をそのまま使う。

腕(arm_enabled=true のとき。arm_serial_node と同じトピック・同じ検証・同じ送信行):
- 購読 /nokosahen/arm/command (String JSON)、発行 /nokosahen/arm/state (String JSON, transient_local depth1)
- 接続時 PING→PONG/BOOT、WDOG、STATUS、以後 HB を heartbeat_hz で送る。BOOT を再受信したら WDOG/STATUS を再送。
- 緊急停止では、頭に GS、腕に STOP ALL を送る。

- 購読 /nokosahen/head/command (String JSON): {"cmd":"greet|bow|look"} / {"cmd":"stop"[,"motor":"A|B"]} /
  {"cmd":"move","motor":"A|B","dir":"F|R","sec":1.0} / {"cmd":"speed","motor":"A|B","pwm":20[,"dir":"F|R"]} / {"cmd":"poll"}
  (speed の dir は A だけ。F=のけぞり=A SPF、R=お辞儀=A SPR、省略=両方向=A SP。B に dir は拒否)
  検証して1行のテキストに直して主へ送る(秒数は0.1〜30.0、小数1桁)。連続運転(F/R)は送らない。
  テスト用の速度(2026-12-04): 管理画面からの speed({"via":"dashboard"} つき)だけ test_pwm_max(既定100)を上限にする。
  トピックへ直接送る speed は、従来どおり 0..255。
  move の任意の "pwm"(1..255)は、その1回の動きだけの速度(A FT 1.0 40)。設定された速度は変わらず、自動復帰の対象にもならない。管理画面経由(via)は speed と同じ上限・動作中拒否。どちらも、既定(A のけぞり=40 / A お辞儀=20 / B=35)以外にすると「テスト用の速度」になり(A は向きごとに記録)、
  test_pwm_revert_sec(既定300秒)の間、新しい速度の設定も動かす操作もなければ、動作が終わってから既定へ戻す(A SPF 40 / A SPR 20 / B SP 35。両向きとも同じ既定なら A SP n 1行にまとめる)。
  {"cmd":"speed_reset"} で、すぐ既定へ戻す。主のBOOT/READY(再起動)でも、既定に戻ったものとして扱う。
- 購読 /nokosahen/soft_estop (Bool): True で GS(あいさつの中断+AとB停止)を送る(解除しても自動再開しない)
- 発行 /nokosahen/head/state (String JSON, transient_local depth1): connected, a_state/a_pwm(=a_pwm_f)/a_pwm_f(のけぞり)/a_pwm_r(お辞儀)/a_rem, b_state/b_pwm/b_rem,
  greet_running(greet/bow/look のどれかが動作中), sequence("greet"/"bow"/"look"/""), last_event, last_reject, stamp,
  test_pwm_active(bool), test_pwm_revert_in(あと何秒で既定へ戻すか), test_pwm_max, test_pwm_revert_sec, pwm_default_a(=pwm_default_a_f), pwm_default_a_f, pwm_default_a_r, pwm_default_b

シリアル port の既定は空(=未接続のまま。落ちない)。by-id の固定名を指定する。
通信ロジックは HeadBridge(rclpy不要・シリアルは opener で差し替え可能)。HeadSerialNode はROSとの薄い接続だけ。
"""
from __future__ import annotations

import json
import threading
import time
from typing import Callable, Optional

from nokosahen_core import arm_protocol as AP
from nokosahen_core import head_protocol as P
from nokosahen_core.arm_serial_node import ArmBridge

try:  # rclpy が無い環境(テスト・PC)でも HeadBridge は使えるようにする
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
    if "://" in port:   # socket://host:port / rfc2217://... など(2台目Jetsonの uno_serial_gateway 経由。DTRはゲートウェイ側が管理し、接続でUnoはリセットされない)
        return serial.serial_for_url(port, baudrate=baud, timeout=0.1, write_timeout=0.5)
    return serial.Serial(port, baud, timeout=0.1, write_timeout=0.5)


class HeadBridge:
    """シリアル接続・再接続・状態の定期確認・コマンド送信・状態保持。スレッド安全。"""

    def __init__(self, opener: Callable = default_opener, port: str = "", baud: int = 115200,
                 poll_sec: float = 5.0, silence_sec: float = 20.0, reconnect_sec: float = 2.0,
                 handshake_sec: float = 6.0, greet_max_sec: float = 30.0, manual_max_sec: float = P.SEC_MAX,
                 test_pwm_max: int = 100, test_pwm_revert_sec: float = 300.0,
                 enabled: bool = True, arm_enabled: bool = False, watchdog_ms: int = 1500, heartbeat_hz: float = 2.0,
                 clock: Callable[[], float] = time.time, mono: Callable[[], float] = time.monotonic,
                 log: Optional[Callable[[str, str], None]] = None):
        self.opener = opener
        self.port, self.baud = (port or "").strip(), baud
        self.poll_sec = float(poll_sec)
        self.silence_sec = float(silence_sec)
        self.reconnect_sec = float(reconnect_sec)
        self.handshake_sec = float(handshake_sec)
        self.greet_max_sec = float(greet_max_sec)
        self.manual_max_sec = float(manual_max_sec)
        self.test_pwm_max = max(1, min(255, int(test_pwm_max)))
        self.test_pwm_revert_sec = max(1.0, float(test_pwm_revert_sec))
        self._test_over: dict = {}       # テスト用の速度にしているもの {"AF": 60, "AR": 40, "B": 50}(AF=Aのけぞり、AR=Aお辞儀。既定と同じ値は入れない)
        self._test_deadline = 0.0        # この時刻(mono)を過ぎて、動作中でなければ、既定へ戻す
        self.enabled = enabled
        self.arm_enabled = bool(arm_enabled)
        self.watchdog_ms = int(watchdog_ms)
        self.hb_period = 1.0 / heartbeat_hz if heartbeat_hz and heartbeat_hz > 0 else 0.0
        # 腕の状態の保持と state の組み立ては ArmBridge をそのまま使う(通信はこのクラスが1本で行う)
        self.arm = ArmBridge(opener=opener, port=port, baud=baud, clock=clock, mono=mono)
        self._last_hb = 0.0
        self.clock, self.mono = clock, mono
        self._log = log or (lambda level, msg: None)
        self._ser = None
        self._wlock = threading.Lock()   # 書き込みの直列化
        self._slock = threading.Lock()   # 状態の保護
        self._rxbuf = b""
        self._discard = False
        self._next_connect = 0.0
        self._last_poll = 0.0
        self._last_rx = 0.0
        self._warned_open = ""
        self._warned_empty = False
        self._greet_since: Optional[float] = None
        self._seq = ""                # 動作中の一連の動き("greet"/"bow"/"look")
        self.connected = False
        self.st: dict = {}            # a_* / b_*
        self.last_event = ""
        self.last_reject = ""
        self.last_response = ""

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
            self._greet_since = None
            self._seq = ""
        try:
            ser.close()
        except Exception:  # noqa: BLE001
            pass
        self._next_connect = self.mono() + self.reconnect_sec

    # ---- ROSからの入口 ----
    def greet_running(self) -> bool:
        with self._slock:
            return self._greet_active_locked()

    def _greet_active_locked(self) -> bool:
        if self._greet_since is None:
            return False
        if self.mono() - self._greet_since > self.greet_max_sec:  # GEND が来ないまま長い: 終わったとみなす
            self._greet_since = None
            self._seq = ""
            return False
        return True

    def _reject(self, msg: str):
        with self._slock:
            self.last_reject = msg
        self.log("warn", f"head command を拒否: {msg}")

    def handle_command_json(self, text: str):
        """/nokosahen/head/command の文字列を処理。(送ったか, 理由) を返す。"""
        try:
            cmd = json.loads(text)
        except (ValueError, TypeError):
            self._reject("invalid json")
            return False, "invalid json"
        return self.handle_command(cmd)

    # ---- テスト用の速度 ----
    def _motor_running_locked(self) -> bool:
        return any(self.st.get(p + "_state") in ("FWD", "REV") for p in ("a", "b"))

    @staticmethod
    def _speed_keys(motor: str, dir_=None) -> list:
        if motor == "B":
            return ["B"]
        return {"F": ["AF"], "R": ["AR"]}.get(dir_, ["AF", "AR"])

    @staticmethod
    def _default_of(key: str) -> int:
        return {"AF": P.DEFAULT_PWM["A"], "AR": P.DEFAULT_PWM_A_REV, "B": P.DEFAULT_PWM["B"]}[key]

    def _note_speed(self, motor: str, pwm: int, dir_=None):
        with self._slock:
            for k in self._speed_keys(motor, dir_):
                if pwm == self._default_of(k):
                    self._test_over.pop(k, None)
                else:
                    self._test_over[k] = pwm
            self._test_deadline = self.mono() + self.test_pwm_revert_sec if self._test_over else 0.0

    def _touch_test_pwm(self):
        """動かす操作があった: テスト用の速度を使用中なら、自動で戻すまでの時間を延ばす。"""
        with self._slock:
            if self._test_over:
                self._test_deadline = self.mono() + self.test_pwm_revert_sec

    def _forget_test_pwm(self):
        with self._slock:
            self._test_over = {}
            self._test_deadline = 0.0

    def _revert_test_pwm(self, keys) -> bool:
        """keys(AF/AR/B)を既定へ戻す行を送る。A の両向きが同じ既定なら「A SP n」1行(後方互換)。"""
        keys = set(keys)
        lines = []
        if {"AF", "AR"} <= keys and self._default_of("AF") == self._default_of("AR"):
            lines.append(f"A SP {self._default_of('AF')}")
        else:
            if "AF" in keys:
                lines.append(f"A SPF {self._default_of('AF')}")
            if "AR" in keys:
                lines.append(f"A SPR {self._default_of('AR')}")
        if "B" in keys:
            lines.append(f"B SP {self._default_of('B')}")
        ok = True
        for ln in lines:
            ok = self.send_line(ln + "\n") and ok
        return ok

    def reset_test_pwm(self):
        """既定(A のけぞり=40 / お辞儀=20 / B=35)へ戻す。動作中・未接続は拒否。(送ったか, 理由)"""
        with self._slock:
            busy = self._greet_active_locked() or self._motor_running_locked()
        if busy:
            self._reject("busy (speed_reset)")
            return False, "busy"
        if not self.connected or self._ser is None:
            self._reject("not connected")
            return False, "not connected"
        if not self._revert_test_pwm(("AF", "AR", "B")):
            return False, "not connected"
        self._forget_test_pwm()
        return True, "speed reset"

    def _maybe_revert_test_pwm(self):
        with self._slock:
            if not self._test_over or self.mono() < self._test_deadline or not self.connected:
                return
            if self._greet_active_locked() or self._motor_running_locked():
                return   # 動作が終わってから戻す
            motors = sorted(self._test_over)
        if self._revert_test_pwm(motors):
            self._forget_test_pwm()
            self.log("info", "テスト用の速度を、既定に戻しました")

    def handle_command(self, cmd):
        if isinstance(cmd, dict) and cmd.get("cmd") == "speed_reset":
            return self.reset_test_pwm()
        reason = P.validate_command(cmd, self.manual_max_sec) if isinstance(cmd, dict) else "command is not an object"
        if reason:
            self._reject(f"{reason}: {cmd!r}")
            return False, reason
        n = P.normalize_command(cmd, self.manual_max_sec)
        c = n["cmd"]
        if cmd.get("via") == "dashboard" and (c == "speed" or (c == "move" and "pwm" in n)):   # 管理画面から: 上限と、動作中の拒否(トピック直送は、従来どおり 0..255。move の pwm=その1回だけの PWM も同じ作法)
            with self._slock:
                running = self._motor_running_locked()
            why = ""
            if not 1 <= n["pwm"] <= self.test_pwm_max:
                why = f"pwm must be 1..{self.test_pwm_max}"
            elif running:
                why = "motor running"
            if why:
                self._reject(f"{why}: {cmd!r}")
                return False, why
        if c in P.SEQUENCE_CMDS or c in ("move", "speed"):
            with self._slock:
                busy = self._greet_active_locked()
                running = self._seq or "greet"
            if busy:
                why = f"{running} running" if c in P.SEQUENCE_CMDS else f"{running} running (only stop is accepted)"
                self._reject(why)
                return False, why
        lines = P.build_lines(n, self.manual_max_sec)
        if lines is None:  # 通常ここには来ない
            return False, "build failed"
        if not self.connected or self._ser is None:
            if c != "stop":
                self._reject("not connected")
            else:  # 止めるは、未接続でも試す(つながっていれば送る)
                self.send_line(lines[0])
            return False, "not connected"
        if c in P.SEQUENCE_CMDS:
            with self._slock:
                self._greet_since = self.mono()   # 二重起動の抑止は、GSTART を待たずに、送った時点から
                self._seq = c
        for ln in lines:
            if not self.send_line(ln):
                with self._slock:
                    if c in P.SEQUENCE_CMDS:
                        self._greet_since = None
                        self._seq = ""
                return False, "not connected"
        if c == "speed":
            self._note_speed(n["motor"], n["pwm"], n.get("dir"))
        elif c in P.SEQUENCE_CMDS or c == "move":
            self._touch_test_pwm()
        return True, " / ".join(x.strip() for x in lines)

    # ---- 腕(arm_enabled のとき。arm_serial_node と同じ検証・同じ送信行) ----
    def handle_arm_command_json(self, text: str):
        """/nokosahen/arm/command の文字列を処理。(送ったか, 理由) を返す。"""
        try:
            cmd = json.loads(text)
        except (ValueError, TypeError):
            self.log("warn", "arm command: 不正なJSONを拒否")
            return False, "invalid json"
        return self.handle_arm_command(cmd)

    def handle_arm_command(self, cmd):
        if not self.arm_enabled:
            return False, "arm disabled"
        reason = AP.validate_command(cmd)
        if reason:
            self.log("warn", f"arm command を拒否: {reason}: {cmd!r}")
            return False, reason
        line = AP.build_command(cmd)
        if line is None:  # 通常ここには来ない
            return False, "build failed"
        if not self.send_line(line):
            if cmd.get("cmd") != "stop":
                self.log("warn", f"未接続のため {line.strip()} を送れません")
            return False, "not connected"
        return True, line.strip()

    def arm_state_dict(self) -> dict:
        self.arm.connected = bool(self.connected)
        return self.arm.state_dict()

    def _arm_after_connect(self):
        self.send_line(f"WDOG {self.watchdog_ms}\n")
        self.send_line("STATUS\n")
        self._last_hb = self.mono()

    def emergency_stop(self) -> bool:
        ok = self.send_line("GS\n")
        if self.arm_enabled:
            self.send_line("STOP ALL\n")
        return ok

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
        # Unoは接続でリセットされることがあるので、状態行(AST/BST)か ready(腕ありなら PONG/BOOT も)が返るまで AP / BP(/PING)を繰り返す
        t_end = self.mono() + self.handshake_sec
        ok = False
        next_poll = 0.0
        while self.mono() < t_end and self._ser is ser:
            if self.mono() >= next_poll:
                self.send_line("AP\n")
                self.send_line("BP\n")
                if self.arm_enabled:
                    self.send_line("PING\n")
                next_poll = self.mono() + 1.0
            for kind, line in self._read_lines():
                if kind in ("AST", "BST", "READY") or (self.arm_enabled and kind in ("arm:PONG", "arm:BOOT")):
                    ok = True
                self._on_line(kind, line, handshake=True)
            if ok:
                break
        if not ok:
            if self._ser is ser:
                self.log("warn", "Unoから応答がありません。再接続します")
                self._drop(ser)
            return
        self._warned_open = ""
        with self._slock:
            self.connected = True
        self.log("info", f"Unoに接続しました({self.port})")
        self._last_rx = self._last_poll = self.mono()
        self.send_line("AP\n")   # 接続直後に、AとBの状態を読む
        self.send_line("BP\n")
        if self.arm_enabled:
            self._arm_after_connect()

    # ---- 受信 ----
    def _read_lines(self):
        ser = self._ser
        if ser is None:
            return []
        try:
            data = ser.read(1024)
        except Exception as exc:  # noqa: BLE001
            self.log("warn", f"シリアル読み取り失敗: {exc}")
            self._drop(ser)
            return []
        out = []
        if not data:
            return out
        max_line = max(P.MAX_LINE, AP.MAX_LINE) if self.arm_enabled else P.MAX_LINE   # 腕のST行は約330文字
        self._rxbuf += data
        while b"\n" in self._rxbuf:
            raw, self._rxbuf = self._rxbuf.split(b"\n", 1)
            if self._discard:       # 長すぎた行の残り
                self._discard = False
                continue
            line = raw.decode("ascii", errors="replace").strip()
            if len(line) > max_line or not line:
                continue
            kind = P.classify_line(line)
            if kind == "UNKNOWN" and self.arm_enabled:   # 先頭語で、頭と腕に振り分ける
                akind = AP.classify_line(line)
                if akind != "UNKNOWN":
                    kind = "arm:" + akind
            out.append((kind, line))
        if len(self._rxbuf) > max_line:  # 改行が来ないまま長い: 捨てる
            self._rxbuf = b""
            self._discard = True
        return out

    def _on_line(self, kind: str, line: str, handshake: bool = False):
        if kind == "UNKNOWN":
            return
        if kind.startswith("arm:"):
            akind = kind[4:]
            with self._slock:
                self._last_rx = self.mono()
            # 状態の保持は ArmBridge と同じ(handshake=True で、ArmBridge 側の再送処理は抑える)
            self.arm._on_line(akind, line, handshake=True)
            if akind == "BOOT":
                self._forget_test_pwm()   # 主が再起動した: 速度はファームの既定に戻っている
            if akind == "BOOT" and not handshake and self.connected and self.arm_enabled:
                self.log("warn", "Unoが再起動しました。腕の設定を再送します")
                self._arm_after_connect()
            return
        if kind == "READY":
            self._forget_test_pwm()
        d = P.parse_line(line)
        if d is None:
            return
        with self._slock:
            self._last_rx = self.mono()
            if kind in ("AST", "BST"):
                p = kind[0].lower()
                self.st[p + "_state"] = d["state"]
                if "pwm" in d:
                    self.st[p + "_pwm"] = d["pwm"]
                    if p == "a":
                        self.st["a_pwm_f"] = d["pwm"]   # pwm はのけぞり用(F)
                if "pwm_r" in d and p == "a":
                    self.st["a_pwm_r"] = d["pwm_r"]     # お辞儀用(R)
                if "rem" in d:
                    self.st[p + "_rem"] = d["rem"]
            elif kind in ("AOK", "BOK"):
                self.last_response = kind
            elif kind == "GSTART":
                self._greet_since = self.mono()
                self._seq = self._seq or "greet"
                self.last_event = "GSTART"
            elif kind == "GSTEP":
                self.last_event = f"GSTEP {d['n']} {d['target']} {d['cmd']}"
            elif kind == "GEND":
                self._greet_since = None
                self._seq = ""
                self.last_event = f"GEND {d['result']}"
            elif kind in ("GERR", "AERR", "BERR", "AEND", "AWD"):
                if kind == "GERR" and d["msg"].startswith("BUSY"):
                    self._greet_since = self._greet_since if self._greet_since is not None else self.mono()
                    self._seq = self._seq or "greet"
                elif kind == "GERR":
                    self._greet_since = None   # 続けて GEND abort が来る。来なくても止まっているので解除
                self.last_event = f"{kind} {d['msg']}".strip()

    # ---- 1ステップ(スレッドから繰り返し呼ぶ) ----
    def step(self):
        if not self.enabled:
            time.sleep(0.1)
            return
        if self._ser is None:
            if not self.port:   # 既定は空 = 未接続のまま(落ちない)
                if not self._warned_empty:
                    self._warned_empty = True
                    self.log("info", "port が空です(頭は未接続のまま待機)")
                time.sleep(0.2)
                return
            if self.mono() >= self._next_connect:
                self._connect()
            else:
                time.sleep(0.05)
            return
        for kind, line in self._read_lines():
            self._on_line(kind, line)
        if self._ser is None:
            return
        now = self.mono()
        if self.silence_sec > 0 and now - self._last_rx > self.silence_sec:
            self.log("warn", "Unoからの行が途絶えました。再接続します")
            self._drop(self._ser)
            return
        if self.poll_sec > 0 and now - self._last_poll >= self.poll_sec:
            self._last_poll = now
            self.send_line("AP\n")
            self.send_line("BP\n")
        if self.arm_enabled and self.hb_period and self._ser is not None and now - self._last_hb >= self.hb_period:
            self._last_hb = now
            self.send_line("HB\n")
        self._maybe_revert_test_pwm()

    # ---- 状態 ----
    def state_dict(self) -> dict:
        with self._slock:
            st = dict(self.st)
            active = bool(self._test_over)
            return {
                "stamp": self.clock(),
                "connected": bool(self.connected),
                "a_state": st.get("a_state", ""),
                "a_pwm": st.get("a_pwm", 0),   # = a_pwm_f(後方互換)
                "a_pwm_f": st.get("a_pwm_f", 0),
                "a_pwm_r": st.get("a_pwm_r", 0),
                "a_rem": st.get("a_rem", 0.0),
                "b_state": st.get("b_state", ""),
                "b_pwm": st.get("b_pwm", 0),
                "b_rem": st.get("b_rem", 0.0),
                "greet_running": self._greet_active_locked(),
                "sequence": self._seq if self._greet_active_locked() else "",
                "last_event": self.last_event,
                "last_reject": self.last_reject,
                "last_response": self.last_response,
                "test_pwm_active": active,
                "test_pwm_revert_in": round(max(0.0, self._test_deadline - self.mono()), 1) if active else 0.0,
                "test_pwm_max": self.test_pwm_max,
                "test_pwm_revert_sec": self.test_pwm_revert_sec,
                "pwm_default_a": P.DEFAULT_PWM["A"],   # = pwm_default_a_f(後方互換)
                "pwm_default_a_f": P.DEFAULT_PWM["A"],
                "pwm_default_a_r": P.DEFAULT_PWM_A_REV,
                "pwm_default_b": P.DEFAULT_PWM["B"],
            }

    def shutdown(self):
        """終了時: 接続中なら GS を送って(状態が不明でも害はない)閉じる。"""
        if self.connected:
            self.emergency_stop()
        ser = self._ser
        if ser is not None:
            self._drop(ser)


class HeadSerialNode(Node):  # type: ignore[misc]
    def __init__(self, opener: Callable = default_opener):
        super().__init__("head_serial_node")
        d = self.declare_parameter
        # port は /dev/serial/by-id/usb-Arduino_...-if00 のような固定名を推奨(ttyACM番号は変わる)。空=未接続のまま
        d("port", "")
        d("baud", 115200)
        d("poll_sec", 5.0)
        d("silence_sec", 20.0)
        d("state_publish_hz", 2.0)
        d("reconnect_sec", 2.0)
        d("manual_max_sec", P.SEC_MAX)
        # テスト用の速度(管理画面から変える速度)の上限と、自動で既定へ戻すまでの秒数
        d("test_pwm_max", 100)
        d("test_pwm_revert_sec", 300.0)
        d("enabled", True)
        # 腕も同じ主Unoのシリアルで話す(arm_serial_node の代わり。同じポートを2つのノードで開かない)
        d("arm_enabled", True)
        d("watchdog_ms", 1500)
        d("heartbeat_hz", 2.0)

        def g(n):
            return self.get_parameter(n).value

        log = self.get_logger()

        # rclpy は、1つの呼び出し箇所から、重大度の違うログを出すと
        # ValueError("Logger severity cannot be changed between calls.") で落ちる。
        # 重大度ごとに、別の呼び出し箇所にする(arm_serial_node と同じ作法)。
        def _log_by_level(lv, m):
            if lv == "warn":
                log.warning(m)
            elif lv == "error":
                log.error(m)
            else:
                log.info(m)
        self.bridge = HeadBridge(
            opener=opener, port=str(g("port")), baud=int(g("baud")), poll_sec=float(g("poll_sec")),
            silence_sec=float(g("silence_sec")), reconnect_sec=float(g("reconnect_sec")),
            manual_max_sec=float(g("manual_max_sec")),
            test_pwm_max=int(g("test_pwm_max")), test_pwm_revert_sec=float(g("test_pwm_revert_sec")), enabled=bool(g("enabled")),
            arm_enabled=bool(g("arm_enabled")), watchdog_ms=int(g("watchdog_ms")),
            heartbeat_hz=float(g("heartbeat_hz")), log=_log_by_level)
        qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=QoSReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(String, "/nokosahen/head/state", qos)
        self.create_subscription(String, "/nokosahen/head/command", self._on_command, 10)
        self.create_subscription(Bool, "/nokosahen/soft_estop", self._on_estop, 10)
        self.arm_pub = None
        if self.bridge.arm_enabled:   # 管理画面の ArmController がそのまま動くよう、arm_serial_node と同じトピック
            self.arm_pub = self.create_publisher(String, "/nokosahen/arm/state", qos)
            self.create_subscription(String, "/nokosahen/arm/command", self._on_arm_command, 10)
        hz = max(1.0, float(g("state_publish_hz")))  # 1Hz以上
        self.create_timer(1.0 / hz, self._publish_state)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="head_serial", daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                self.bridge.step()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"head_serial スレッド例外: {exc}")
                time.sleep(0.5)

    def _on_command(self, msg):
        self.bridge.handle_command_json(msg.data)

    def _on_arm_command(self, msg):
        self.bridge.handle_arm_command_json(msg.data)

    def _on_estop(self, msg):
        if msg.data:
            self.bridge.emergency_stop()

    def _publish_state(self):
        self.pub.publish(String(data=json.dumps(self.bridge.state_dict(), ensure_ascii=False)))
        if self.arm_pub is not None:
            self.arm_pub.publish(String(data=json.dumps(self.bridge.arm_state_dict(), ensure_ascii=False)))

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
    node = HeadSerialNode()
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
