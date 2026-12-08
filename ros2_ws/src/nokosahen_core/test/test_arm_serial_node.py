"""ArmBridge(arm_serial_node の通信ロジック)のテスト。偽シリアルで動かす。rclpy・pyserial不要。
ノード本体(ROS)は rclpy があるときだけ薄く確認する。"""
import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from nokosahen_core.arm_serial_node import ArmBridge, default_opener  # noqa: E402

ST_RUN = ("ST fw=arm_unified mode=BOUNCE state=RUN dir=HOME pwm=100 home=0 far=0 cnt=0 ang=0.00 "
          "homed=0 bounces=3 err=NONE wd=1500")


class FakeSerial:
    """read/write/close を持つ偽シリアル。PINGにはPONGで応える。"""

    def __init__(self, answer_ping=True):
        self.written = []
        self.rx = b""
        self.closed = False
        self.answer_ping = answer_ping
        self.fail_write = False
        self.fail_read = False

    def feed(self, text):
        self.rx += text.encode()

    def write(self, data):
        if self.fail_write:
            raise OSError("write failed")
        line = data.decode().strip()
        self.written.append(line)
        if line == "PING" and self.answer_ping:
            self.feed("BOOT fw=arm_unified proto=1\nPONG fw=arm_unified proto=1\n")

    def read(self, n):
        if self.fail_read:
            raise OSError("device gone")
        out, self.rx = self.rx[:n], self.rx[n:]
        return out

    def close(self):
        self.closed = True


class Env:
    def __init__(self, **kw):
        self.t = 100.0
        self.sers = []
        self.logs = []
        self.open_fail = False
        self.answer_ping = True

        def opener(port, baud):
            if self.open_fail:
                raise OSError("no such device")
            s = FakeSerial(self.answer_ping)
            self.sers.append(s)
            return s

        kw.setdefault("handshake_sec", 0.05)
        self.b = ArmBridge(opener=opener, clock=lambda: 1700000000.0, mono=lambda: self.t,
                           log=lambda lv, m: self.logs.append((lv, m)), **kw)

    @property
    def ser(self):
        return self.sers[-1]

    def connect(self):
        self.b.step()
        return self.b.connected


class ConnectTest(unittest.TestCase):
    def test_connect_sequence_ping_wdog_status(self):
        e = Env(watchdog_ms=1500)
        self.assertTrue(e.connect())
        self.assertEqual(e.ser.written[:3], ["PING", "WDOG 1500", "STATUS"])

    def test_custom_watchdog_value(self):
        e = Env(watchdog_ms=900)
        e.connect()
        self.assertIn("WDOG 900", e.ser.written)

    def test_handshake_failure_not_connected_and_retries(self):
        import time as _t
        e = Env(reconnect_sec=2.0)
        e.answer_ping = False
        e.b.mono = _t.monotonic  # 握手タイムアウトは実時間で
        self.assertFalse(e.connect())
        self.assertTrue(e.ser.closed)
        self.assertFalse(e.b.state_dict()["connected"])

    def test_open_failure_then_retry_after_interval(self):
        e = Env(reconnect_sec=2.0)
        e.open_fail = True
        e.b.step()
        self.assertFalse(e.b.connected)
        e.open_fail = False
        e.b.step()                      # まだ待ち時間
        self.assertFalse(e.b.connected)
        e.t += 2.1
        e.b.step()
        self.assertTrue(e.b.connected)

    def test_open_error_logged_once(self):
        e = Env(reconnect_sec=1.0)
        e.open_fail = True
        for _ in range(4):
            e.b.step()
            e.t += 1.1
        self.assertEqual(len([1 for lv, _ in e.logs if lv == "warn"]), 1)

    def test_read_error_disconnects_then_reconnects(self):
        e = Env(reconnect_sec=2.0)
        e.connect()
        first = e.ser
        first.fail_read = True
        e.b.step()
        self.assertFalse(e.b.connected)
        self.assertTrue(first.closed)
        e.t += 2.1
        e.b.step()
        self.assertTrue(e.b.connected)
        self.assertIsNot(e.ser, first)
        self.assertIn("WDOG 1500", e.ser.written)   # 再接続でもWDOG再設定

    def test_write_error_disconnects(self):
        e = Env()
        e.connect()
        e.ser.fail_write = True
        ok, _ = e.b.handle_command({"cmd": "start"})
        self.assertFalse(ok)
        self.assertFalse(e.b.connected)

    def test_disabled_never_opens(self):
        e = Env(enabled=False)
        import time as _t
        e.b.step()
        self.assertEqual(e.sers, [])
        self.assertFalse(e.b.state_dict()["connected"])
        _ = _t

    def test_uno_reboot_resends_wdog(self):
        e = Env()
        e.connect()
        e.ser.written.clear()
        e.ser.feed("BOOT fw=arm_unified proto=1\n")
        e.b.step()
        self.assertEqual(e.ser.written[:2], ["WDOG 1500", "STATUS"])

    def test_default_opener_without_pyserial_gives_clear_error(self):
        saved = sys.modules.get("serial", "absent")
        sys.modules["serial"] = None        # import serial を失敗させる
        try:
            with self.assertRaises(RuntimeError) as cm:
                default_opener("/dev/null", 115200)
            self.assertIn("pyserial", str(cm.exception))
        finally:
            if saved == "absent":
                del sys.modules["serial"]
            else:
                sys.modules["serial"] = saved

    def test_missing_pyserial_logged_as_error(self):
        e = Env()
        e.b.opener = lambda p, b: (_ for _ in ()).throw(RuntimeError("pyserial が未インストールです"))
        e.b.step()
        self.assertEqual(e.logs[0][0], "error")


class CommandTest(unittest.TestCase):
    def setUp(self):
        self.e = Env()
        self.e.connect()
        self.e.ser.written.clear()

    def test_each_valid_command_sent(self):
        cases = [
            ({"cmd": "start"}, "START"), ({"cmd": "stop"}, "STOP ALL"), ({"cmd": "home"}, "HOME"),
            ({"cmd": "goto", "deg": 45.0}, "GOTO 45.00"), ({"cmd": "jog", "dir": "-"}, "JOG -"),
            ({"cmd": "speed", "pwm": 120}, "SPEED 120"), ({"cmd": "mode", "mode": "mech"}, "MODE MECH"),
        ]
        for cmd, line in cases:
            ok, _ = self.e.b.handle_command_json(json.dumps(cmd))
            self.assertTrue(ok, cmd)
            self.assertEqual(self.e.ser.written[-1], line)

    def test_rejected_sends_nothing_and_warns(self):
        bad = ["{not json", "[]", '{"cmd":"fly"}', '{"cmd":"goto","deg":"x"}', '{"cmd":"speed","pwm":300}',
               '{"cmd":"jog","dir":"x"}', "null", '{"cmd":"mode","mode":"z"}']
        for t in bad:
            ok, _ = self.e.b.handle_command_json(t)
            self.assertFalse(ok, t)
        self.assertEqual(self.e.ser.written, [])
        self.assertGreaterEqual(len([1 for lv, _ in self.e.logs if lv == "warn"]), len(bad))

    def test_command_when_disconnected_rejected(self):
        e = Env()
        ok, why = e.b.handle_command({"cmd": "start"})
        self.assertFalse(ok)
        self.assertEqual(why, "not connected")

    def test_stop_is_immediate_even_with_other_commands_pending(self):
        # 他コマンドの後でもstopは待たされず、即その場で書き込まれる(キューを介さない)
        self.e.b.handle_command({"cmd": "jog", "dir": "+"})
        self.e.b.handle_command({"cmd": "stop"})
        self.assertEqual(self.e.ser.written, ["JOG +", "STOP ALL"])

    def test_stop_not_blocked_by_wdog_or_hb_state(self):
        # 書き込みロックは短時間だけ。ロック取得可能なら即STOP
        self.assertTrue(self.e.b._wlock.acquire(timeout=0.1))
        self.e.b._wlock.release()
        self.assertTrue(self.e.b.emergency_stop())

    def test_soft_estop_path_sends_stop(self):
        self.assertTrue(self.e.b.emergency_stop())
        self.assertEqual(self.e.ser.written, ["STOP ALL"])
        # 解除相当(何もしない)でSTART等は自動で出ない
        self.e.b.step()
        self.assertNotIn("START", self.e.ser.written)

    def test_estop_when_disconnected_is_harmless(self):
        e = Env()
        self.assertFalse(e.b.emergency_stop())

    def test_shutdown_sends_stop(self):
        self.e.b.shutdown()
        self.assertEqual(self.e.ser.written[-1], "STOP ALL")
        self.assertTrue(self.e.ser.closed)
        self.assertFalse(self.e.b.connected)


class HeartbeatAndRxTest(unittest.TestCase):
    def test_heartbeat_period(self):
        e = Env(heartbeat_hz=2.0)
        e.connect()
        e.ser.written.clear()
        e.t += 0.2
        e.b.step()
        self.assertEqual(e.ser.written, [])
        e.t += 0.4
        e.b.step()
        self.assertEqual(e.ser.written, ["HB"])
        e.t += 0.2
        e.b.step()
        self.assertEqual(e.ser.written, ["HB"])
        e.t += 0.4
        e.b.step()
        self.assertEqual(e.ser.written, ["HB", "HB"])

    def test_no_heartbeat_when_disabled_rate(self):
        e = Env(heartbeat_hz=0)
        e.connect()
        e.ser.written.clear()
        e.t += 10
        e.b.step()
        self.assertEqual(e.ser.written, [])

    def test_status_response_event_parsed_into_state(self):
        e = Env()
        e.connect()
        e.ser.feed(ST_RUN + "\nOK STOP\nEVT BOUNCE n=4\n# 説明\nnonsense\nST pwm=bad\n")
        e.b.step()
        s = e.b.state_dict()
        self.assertEqual(s["state"], "RUN")
        self.assertEqual(s["pwm"], 100)
        self.assertEqual(s["bounces"], 3)
        self.assertEqual(s["last_response"], "OK STOP")
        self.assertEqual(s["last_event"], "BOUNCE n=4")

    def test_partial_lines_and_overlong_lines(self):
        e = Env()
        e.connect()
        e.ser.feed("ST mode=ME")
        e.b.step()
        self.assertEqual(e.b.state_dict()["mode"], "")
        e.ser.feed("CH state=IDLE\n")
        e.b.step()
        self.assertEqual(e.b.state_dict()["mode"], "MECH")
        e.ser.feed("X" * 600)
        e.b.step()
        e.b.step()
        e.b.step()
        e.ser.feed("YYY\nST state=RUN\n")
        e.b.step()
        self.assertEqual(e.b.state_dict()["state"], "RUN")

    def test_state_json_shape(self):
        e = Env()
        e.connect()
        e.ser.feed(ST_RUN + "\n")
        e.b.step()
        s = json.loads(json.dumps(e.b.state_dict()))
        self.assertEqual(
            set(s),
            {"stamp", "connected", "fw", "mode", "state", "dir", "pwm", "home", "far", "cnt", "ang_deg",
             "homed", "bounces", "err", "last_response", "last_event",
             "proto", "run", "altcycles", "altpause", "left", "right"})
        self.assertIs(s["connected"], True)
        self.assertIs(s["home"], False)
        self.assertEqual(s["stamp"], 1700000000.0)
        self.assertEqual(s["dir"], "HOME")
        self.assertEqual(s["err"], "NONE")
        self.assertIsInstance(s["ang_deg"], float)

    def test_state_when_never_connected(self):
        e = Env()
        s = e.b.state_dict()
        self.assertIs(s["connected"], False)
        self.assertEqual(s["fw"], "arm_unified")


ST_V2 = ST_RUN + (" rstate=JOG rdir=FAR rpwm=40 rhome=1 rfar=0 rbounces=5 rerr=LEG_TIMEOUT lspeed=15 rspeed=20 "
                  "ldirinv=0 rdirinv=1 run=ALT altcycles=3 altpause=300")


class V2Test(unittest.TestCase):
    def setUp(self):
        self.e = Env()
        self.e.connect()
        self.e.ser.written.clear()

    def test_v2_commands_sent(self):
        cases = [
            ({"cmd": "start", "target": "L"}, "START L"), ({"cmd": "start", "target": "alt"}, "START ALT"),
            ({"cmd": "start", "target": "r"}, "START R"), ({"cmd": "stop", "target": "R"}, "STOP R"),
            ({"cmd": "speed", "target": "R", "pwm": 15}, "SPEED R 15"),
            ({"cmd": "jog", "target": "L", "dir": "+"}, "JOG L +"),
            ({"cmd": "dirinv", "target": "R", "value": True}, "DIRINV R 1"),
            ({"cmd": "dirinv", "value": False}, "DIRINV L 0"),
            ({"cmd": "save"}, "SAVE"), ({"cmd": "load"}, "LOAD"), ({"cmd": "defaults"}, "DEFAULTS"),
            ({"cmd": "altpause", "ms": 300}, "ALTPAUSE 300"),
        ]
        for cmd, line in cases:
            ok, _ = self.e.b.handle_command_json(json.dumps(cmd))
            self.assertTrue(ok, cmd)
            self.assertEqual(self.e.ser.written[-1], line)

    def test_v2_rejected_sends_nothing(self):
        bad = ['{"cmd":"start","target":"X"}', '{"cmd":"start","target":1}', '{"cmd":"stop","target":"ALT"}',
               '{"cmd":"speed","target":"ALL","pwm":5}', '{"cmd":"speed","target":"R","pwm":true}',
               '{"cmd":"speed","target":"R","pwm":1.5}', '{"cmd":"speed","pwm":"9"}',
               '{"cmd":"jog","target":"ALT","dir":"+"}', '{"cmd":"dirinv","target":"R","value":1}',
               '{"cmd":"dirinv","target":"R"}', '{"cmd":"altpause","ms":5001}', '{"cmd":"altpause","ms":-1}',
               '{"cmd":"altpause","ms":true}', '{"cmd":"altpause","ms":1.5}', '{"cmd":"goto","deg":NaN}']
        for t in bad:
            ok, _ = self.e.b.handle_command_json(t)
            self.assertFalse(ok, t)
        self.assertEqual(self.e.ser.written, [])

    def test_stop_all_immediate_bypasses_queue(self):
        self.e.b.handle_command({"cmd": "start", "target": "ALT"})
        self.e.b.handle_command({"cmd": "stop"})
        self.assertEqual(self.e.ser.written, ["START ALT", "STOP ALL"])

    def test_soft_estop_sends_stop_all(self):
        self.assertTrue(self.e.b.emergency_stop())
        self.assertEqual(self.e.ser.written, ["STOP ALL"])

    def test_v2_status_parsed(self):
        self.e.ser.feed(ST_V2 + "\n")
        self.e.b.step()
        s = json.loads(json.dumps(self.e.b.state_dict()))
        self.assertEqual(s["run"], "ALT")
        self.assertEqual(s["altcycles"], 3)
        self.assertEqual(s["altpause"], 300)
        self.assertEqual(s["proto"], 1)   # 接続時の応答が proto=1 なので 1
        self.assertEqual(s["left"], {"state": "RUN", "dir": "HOME", "pwm": 100, "home": False, "far": False,
                                     "bounces": 3, "err": "NONE", "speed": 15, "dirinv": False})
        self.assertEqual(s["right"], {"state": "JOG", "dir": "FAR", "pwm": 40, "home": True, "far": False,
                                      "bounces": 5, "err": "LEG_TIMEOUT", "speed": 20, "dirinv": True})
        self.assertIs(s["right"]["dirinv"], True)
        self.assertEqual(s["state"], "RUN")   # v1キーは左の値のまま

    def test_v1_status_defaults_right(self):
        self.e.ser.feed(ST_RUN + "\n")
        self.e.b.step()
        s = self.e.b.state_dict()
        self.assertEqual(s["right"], {"state": "IDLE", "dir": "NONE", "pwm": 0, "home": False, "far": False,
                                      "bounces": 0, "err": "NONE", "speed": 0, "dirinv": False})
        self.assertEqual(s["run"], "NONE")
        self.assertEqual(s["altcycles"], 0)
        self.assertEqual(s["left"]["state"], "RUN")

    def test_proto_from_pong_boot_default_one(self):
        e = Env()
        self.assertEqual(e.b.state_dict()["proto"], 1)
        e.connect()                                  # FakeSerial は proto=1 で応答
        self.assertEqual(e.b.state_dict()["proto"], 1)
        e.ser.feed("BOOT fw=arm_unified proto=2\n")
        e.b.step()
        self.assertEqual(e.b.state_dict()["proto"], 2)
        e.ser.feed("PONG fw=arm_unified proto=x\n")
        e.b.step()
        self.assertEqual(e.b.state_dict()["proto"], 2)

    def test_new_events_and_bad_lines(self):
        for line, rest in [("EVT LIMIT L HOME", "LIMIT L HOME"), ("EVT BOUNCE L n=4", "BOUNCE L n=4"),
                           ("EVT ALT cycle=3", "ALT cycle=3"), ("EVT ERROR L LEG_TIMEOUT", "ERROR L LEG_TIMEOUT"),
                           ("EVT WDOG_STOP", "WDOG_STOP")]:
            self.e.ser.feed(line + "\n")
            self.e.b.step()
            self.assertEqual(self.e.b.state_dict()["last_event"], rest)
        before = self.e.b.state_dict()
        self.e.ser.feed("# 日本語\n???\nST rpwm=abc\nST ldirinv=2\nERR BUSY\n")
        self.e.b.step()
        after = self.e.b.state_dict()
        self.assertEqual(after["last_response"], "ERR BUSY")
        self.assertEqual(after["right"], before["right"])
        self.assertEqual(after["last_event"], "WDOG_STOP")


class LogSeverityTest(unittest.TestCase):
    def test_no_variable_severity_logging(self):
        import re
        src = (Path(__file__).resolve().parents[1] / "nokosahen_core" / "arm_serial_node.py").read_text(encoding="utf-8")
        self.assertIsNone(re.search(r"getattr\([^)]*log[^)]*\)", src), "getattr でログ関数を切り替えない")
        self.assertIsNone(re.search(r"log\w*\[[^\]]+\]\(", src), "辞書でログ関数を切り替えない")
        self.assertIsNone(re.search(r"get_logger\(\)\.(?!info|warning|error|debug)\w+\(", src))
        m = re.search(r"def _log_by_level\(lv, m\):(.*?)\n        self\.bridge", src, re.S)
        self.assertIsNotNone(m, "_log_by_level が必要")
        body = m.group(1)
        for call in ("log.warning(m)", "log.error(m)", "log.info(m)"):
            self.assertEqual(body.count(call), 1, call)   # 重大度ごとに別の呼び出し箇所
        # ArmBridge 側は level を文字列で渡すだけで、rclpy のログを直接呼ばない
        bridge = src[src.index("class ArmBridge"):src.index("class ArmSerialNode")]
        self.assertNotIn("get_logger", bridge)


class NodeSmokeTest(unittest.TestCase):
    def test_node_importable_and_declares_entry(self):
        try:
            import rclpy  # noqa: F401
        except ImportError:
            self.skipTest("rclpy なし")
        from nokosahen_core import arm_serial_node as m
        self.assertTrue(callable(m.main))
        self.assertTrue(hasattr(m, "ArmSerialNode"))


if __name__ == "__main__":
    unittest.main()
