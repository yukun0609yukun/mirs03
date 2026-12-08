"""HeadBridge(head_serial_node の通信ロジック)のテスト(2026-12-01追加)。偽シリアルで動かす。rclpy・pyserial不要。"""
import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from nokosahen_core.head_serial_node import HeadBridge, default_opener  # noqa: E402

AST_STOP = "AST state=STOP pwm=20 rem=0.0"
BST_STOP = "BST state=STOP pwm=35 out=0 rem=0.0 start=0 end=0 flags=0 seq=1 res=0"


class FakeSerial:
    """read/write/close を持つ偽シリアル。AP/BP には状態行で応える。read のたびに環境の時計を少し進める。"""

    def __init__(self, env, answer=True):
        self.env = env
        self.written = []
        self.rx = b""
        self.closed = False
        self.answer = answer
        self.fail_write = False
        self.fail_read = False

    def feed(self, text):
        self.rx += (text + "\n").encode()

    def write(self, data):
        if self.fail_write:
            raise OSError("write failed")
        line = data.decode().strip()
        self.written.append(line)
        if self.answer and line == "PING":
            self.feed("PONG proto=2")
        elif self.answer and line == "AP":
            self.feed(AST_STOP)
        elif self.answer and line == "BP":
            self.feed(BST_STOP)

    def read(self, n):
        self.env.t += 0.01
        if self.fail_read:
            raise OSError("device gone")
        out, self.rx = self.rx[:n], self.rx[n:]
        return out

    def close(self):
        self.closed = True


class Env:
    def __init__(self, port="/dev/ttyACM9", **kw):
        self.t = 100.0
        self.sers = []
        self.logs = []
        self.open_fail = False
        self.answer = True
        self.opened = 0

        def opener(p, baud):
            self.opened += 1
            if self.open_fail:
                raise OSError("no such device")
            s = FakeSerial(self, self.answer)
            self.sers.append(s)
            return s

        kw.setdefault("handshake_sec", 0.5)
        self.b = HeadBridge(opener=opener, port=port, clock=lambda: 1700000000.0, mono=lambda: self.t,
                            log=lambda lv, m: self.logs.append((lv, m)), **kw)

    @property
    def ser(self):
        return self.sers[-1]

    def connect(self):
        self.b.step()
        return self.b.connected

    def cmd(self, d):
        return self.b.handle_command(d)

    def sent(self):
        return [w for w in self.ser.written if w not in ("AP", "BP")]


class ConnectTest(unittest.TestCase):
    def test_empty_port_never_opens_and_does_not_crash(self):
        e = Env(port="")
        for _ in range(3):
            e.b.step()
        self.assertEqual(e.opened, 0)
        self.assertFalse(e.b.connected)
        d = e.b.state_dict()
        self.assertFalse(d["connected"])
        self.assertEqual(e.cmd({"cmd": "greet"}), (False, "not connected"))

    def test_connect_reads_state_right_after(self):
        e = Env()
        self.assertTrue(e.connect())
        self.assertIn("AP", e.ser.written)
        self.assertIn("BP", e.ser.written)
        e.b.step()   # 接続直後に送った AP/BP の返事を読む
        d = e.b.state_dict()
        self.assertTrue(d["connected"])
        self.assertEqual((d["a_state"], d["a_pwm"], d["a_rem"]), ("STOP", 20, 0.0))
        self.assertEqual((d["b_state"], d["b_pwm"], d["b_rem"]), ("STOP", 35, 0.0))
        self.assertFalse(d["greet_running"])

    def test_ready_line_also_counts_as_alive(self):
        e = Env()
        e.answer = False
        orig = e.b.opener

        def opener(p, b):
            s = orig(p, b)
            s.feed("i2c_master_bridge ready (H=help)")
            return s
        e.b.opener = opener
        self.assertTrue(e.connect())

    def test_open_failure_logged_once_and_retried_later(self):
        e = Env(reconnect_sec=2.0)
        e.open_fail = True
        e.b.step()
        e.b.step()
        self.assertEqual(e.opened, 1)             # 再接続の待ち時間の間は開き直さない
        e.t += 2.5
        e.b.step()
        self.assertEqual(e.opened, 2)
        warns = [m for lv, m in e.logs if lv == "warn"]
        self.assertEqual(len(warns), 1)           # 同じエラーは1回だけ
        e.open_fail = False
        e.t += 2.5
        self.assertTrue(e.connect())

    def test_no_answer_means_not_connected(self):
        e = Env(handshake_sec=0.2)
        e.answer = False
        self.assertFalse(e.connect())
        self.assertTrue(e.ser.closed)
        self.assertTrue(any("応答がありません" in m for _, m in e.logs))

    def test_write_failure_drops_connection(self):
        e = Env()
        e.connect()
        e.ser.fail_write = True
        self.assertEqual(e.cmd({"cmd": "move", "motor": "A", "dir": "F", "sec": 1})[0], False)
        self.assertFalse(e.b.connected)
        self.assertFalse(e.b.state_dict()["connected"])

    def test_read_failure_drops_connection_and_reconnects(self):
        e = Env()
        e.connect()
        e.ser.fail_read = True
        e.b.step()
        self.assertFalse(e.b.connected)
        e.t += 2.5
        self.assertTrue(e.connect())
        self.assertEqual(len(e.sers), 2)

    def test_silence_drops_connection(self):
        e = Env(silence_sec=10.0, poll_sec=0)
        e.connect()
        e.b.step()   # 接続直後の返事を読み切る
        e.t += 11
        e.b.step()
        self.assertFalse(e.b.connected)

    def test_poll_sends_ap_bp_periodically(self):
        e = Env(poll_sec=5.0)
        e.connect()
        n = len(e.ser.written)
        e.t += 1
        e.b.step()
        self.assertEqual(len(e.ser.written), n)
        e.t += 5
        e.b.step()
        self.assertEqual(e.ser.written[n:], ["AP", "BP"])

    def test_disabled_does_nothing(self):
        e = Env(enabled=False)
        e.b.step()
        self.assertEqual(e.opened, 0)


class CommandTest(unittest.TestCase):
    def setUp(self):
        self.e = Env()
        self.e.connect()
        self.e.b.step()

    def test_commands_become_one_line_each(self):
        e = self.e
        self.assertEqual(e.cmd({"cmd": "move", "motor": "B", "dir": "F", "sec": 1.0}), (True, "B FT 1.0"))
        self.assertEqual(e.cmd({"cmd": "move", "motor": "A", "dir": "R", "sec": 2.55}), (True, "A RT 2.6"))
        self.assertEqual(e.cmd({"cmd": "speed", "motor": "A", "pwm": 20}), (True, "A SP 20"))
        self.assertEqual(e.cmd({"cmd": "stop"}), (True, "GS"))
        self.assertEqual(e.cmd({"cmd": "stop", "motor": "B"}), (True, "B S"))
        self.assertEqual(e.sent(), ["B FT 1.0", "A RT 2.6", "A SP 20", "GS", "B S"])

    def test_json_entry(self):
        e = self.e
        self.assertEqual(e.b.handle_command_json(json.dumps({"cmd": "move", "motor": "a", "dir": "f", "sec": 1})), (True, "A FT 1.0"))
        self.assertEqual(e.b.handle_command_json("not json"), (False, "invalid json"))
        self.assertEqual(e.b.handle_command_json("[1]")[0], False)
        self.assertEqual(e.sent(), ["A FT 1.0"])

    def test_invalid_commands_are_not_sent(self):
        e = self.e
        for c in ({"cmd": "move", "motor": "A", "dir": "F", "sec": 31}, {"cmd": "move", "motor": "A", "dir": "F", "sec": 0},
                  {"cmd": "move", "motor": "Z", "dir": "F", "sec": 1}, {"cmd": "speed", "motor": "A", "pwm": 300},
                  {"cmd": "run", "motor": "A"}, {"cmd": "raw"}, None, 5):
            self.assertFalse(e.cmd(c)[0], c)
        self.assertEqual(e.sent(), [])
        self.assertTrue(e.b.state_dict()["last_reject"])

    def test_manual_max_sec_param(self):
        e = Env(manual_max_sec=5.0)
        e.connect()
        self.assertFalse(e.cmd({"cmd": "move", "motor": "A", "dir": "F", "sec": 5.1})[0])
        self.assertTrue(e.cmd({"cmd": "move", "motor": "A", "dir": "F", "sec": 5.0})[0])

    def test_not_connected_rejects(self):
        e = Env()
        self.assertEqual(e.cmd({"cmd": "greet"}), (False, "not connected"))
        self.assertEqual(e.cmd({"cmd": "stop"}), (False, "not connected"))
        self.assertEqual(e.opened, 0)


class GreetTest(unittest.TestCase):
    def setUp(self):
        self.e = Env()
        self.e.connect()
        self.e.b.step()

    def feed(self, *lines):
        for ln in lines:
            self.e.ser.feed(ln)
        self.e.b.step()

    def test_greet_flow(self):
        e = self.e
        self.assertEqual(e.cmd({"cmd": "greet"}), (True, "GREET"))
        self.assertTrue(e.b.state_dict()["greet_running"])   # GSTART を待たずに二重起動を抑止
        self.feed("GSTART", "GSTEP 1 B FT 1.5")
        d = e.b.state_dict()
        self.assertTrue(d["greet_running"])
        self.assertEqual(d["last_event"], "GSTEP 1 B FT 1.5")
        self.feed("AST state=FWD pwm=20 rem=1.8", "BST state=STOP pwm=35 out=0 rem=0.0 start=0 end=0 flags=0 seq=2 res=0")
        d = e.b.state_dict()
        self.assertEqual((d["a_state"], d["a_rem"]), ("FWD", 1.8))
        self.feed("GEND done")
        d = e.b.state_dict()
        self.assertFalse(d["greet_running"])
        self.assertEqual(d["last_event"], "GEND done")

    def test_second_greet_ignored_with_reason(self):
        e = self.e
        self.assertTrue(e.cmd({"cmd": "greet"})[0])
        self.assertEqual(e.cmd({"cmd": "greet"}), (False, "greet running"))
        self.assertEqual(e.sent().count("GREET"), 1)
        self.assertEqual(e.b.state_dict()["last_reject"], "greet running")

    def test_move_and_speed_blocked_during_greet_but_stop_passes(self):
        e = self.e
        e.cmd({"cmd": "greet"})
        self.assertFalse(e.cmd({"cmd": "move", "motor": "A", "dir": "F", "sec": 1})[0])
        self.assertFalse(e.cmd({"cmd": "speed", "motor": "A", "pwm": 10})[0])
        self.assertTrue(e.cmd({"cmd": "stop"})[0])
        self.assertTrue(e.cmd({"cmd": "stop", "motor": "A"})[0])
        self.assertEqual(e.sent(), ["GREET", "GS", "A S"])

    def test_greet_again_after_end_or_abort(self):
        e = self.e
        for end in ("GEND done", "GEND abort", "GEND idle"):
            self.assertTrue(e.cmd({"cmd": "greet"})[0], end)
            self.feed("GSTART", end)
            self.assertFalse(e.b.state_dict()["greet_running"], end)

    def test_gerr_busy_keeps_running_other_gerr_clears(self):
        e = self.e
        e.cmd({"cmd": "greet"})
        self.feed("GERR BUSY")
        self.assertTrue(e.b.state_dict()["greet_running"])
        self.feed("GERR TIMEOUT")
        d = e.b.state_dict()
        self.assertFalse(d["greet_running"])
        self.assertEqual(d["last_event"], "GERR TIMEOUT")

    def test_stuck_flag_times_out(self):
        e = Env(greet_max_sec=30.0, silence_sec=0, poll_sec=0)
        e.connect()
        e.cmd({"cmd": "greet"})
        e.t += 31
        self.assertFalse(e.b.state_dict()["greet_running"])
        self.assertTrue(e.cmd({"cmd": "greet"})[0])

    def test_disconnect_clears_greet(self):
        e = self.e
        e.cmd({"cmd": "greet"})
        e.ser.fail_read = True
        e.b.step()
        d = e.b.state_dict()
        self.assertFalse(d["connected"])
        self.assertFalse(d["greet_running"])

    def test_send_failure_does_not_leave_greet_running(self):
        e = self.e
        e.ser.fail_write = True
        self.assertFalse(e.cmd({"cmd": "greet"})[0])
        self.assertFalse(e.b.state_dict()["greet_running"])


class ReceiveTest(unittest.TestCase):
    def setUp(self):
        self.e = Env()
        self.e.connect()
        self.e.b.step()

    def feed(self, *lines):
        for ln in lines:
            self.e.ser.feed(ln)
        self.e.b.step()

    def test_events(self):
        self.feed("AEND timed stop")
        self.assertEqual(self.e.b.state_dict()["last_event"], "AEND timed stop")
        self.feed("BERR READ_FAILED code=0")
        self.assertEqual(self.e.b.state_dict()["last_event"], "BERR READ_FAILED code=0")
        self.feed("AERR BAD_VALUE")
        self.assertEqual(self.e.b.state_dict()["last_event"], "AERR BAD_VALUE")
        self.feed("AOK")
        self.assertEqual(self.e.b.state_dict()["last_response"], "AOK")

    def test_unknown_and_broken_lines_ignored(self):
        before = self.e.b.state_dict()
        self.feed("garbage", "AST state=", "AST pwm=zz", "BSCAN found 0x08", "GSTEP x", "\x00\x01")
        after = self.e.b.state_dict()
        self.assertEqual(before, after)
        self.assertTrue(self.e.b.connected)

    def test_split_and_oversize_lines(self):
        self.e.ser.rx += b"AST state=FW"
        self.e.b.step()
        self.assertEqual(self.e.b.state_dict()["a_state"], "STOP")
        self.e.ser.rx += b"D pwm=20 rem=1.0\nzzz" + b"x" * 400 + b"\nAST state=REV pwm=20 rem=0.5\n"
        self.e.b.step()
        self.e.b.step()
        d = self.e.b.state_dict()
        self.assertEqual((d["a_state"], d["a_rem"]), ("REV", 0.5))


class EstopTest(unittest.TestCase):
    def test_emergency_stop_sends_gs_and_shutdown_too(self):
        e = Env()
        e.connect()
        self.assertTrue(e.b.emergency_stop())
        self.assertEqual(e.sent(), ["GS"])
        e.b.shutdown()
        self.assertEqual(e.sent(), ["GS", "GS"])
        self.assertTrue(e.ser.closed)

    def test_emergency_stop_without_connection(self):
        e = Env(port="")
        self.assertFalse(e.b.emergency_stop())
        e.b.shutdown()


class StateTest(unittest.TestCase):
    def test_state_json_serializable_and_has_fields(self):
        e = Env()
        d = json.loads(json.dumps(e.b.state_dict()))
        for k in ("stamp", "connected", "a_state", "a_pwm", "a_rem", "b_state", "b_pwm", "b_rem", "greet_running", "last_event"):
            self.assertIn(k, d)
        self.assertFalse(d["connected"])


class SequenceTest(unittest.TestCase):
    """bow / look / greet の二重起動の抑止(動作中は拒否。stop だけ通す)。"""

    def setUp(self):
        self.e = Env()
        self.e.connect()
        self.e.b.step()

    def test_bow_and_look_send_lines(self):
        e = self.e
        self.assertEqual(e.cmd({"cmd": "bow"}), (True, "BOW"))
        d = e.b.state_dict()
        self.assertTrue(d["greet_running"])
        self.assertEqual(d["sequence"], "bow")
        e.ser.feed("GEND done")
        e.b.step()
        d = e.b.state_dict()
        self.assertFalse(d["greet_running"])
        self.assertEqual(d["sequence"], "")
        self.assertEqual(e.cmd({"cmd": "look"}), (True, "LOOK"))
        self.assertEqual(e.b.state_dict()["sequence"], "look")
        self.assertEqual(e.sent(), ["BOW", "LOOK"])

    def test_greet_sets_sequence(self):
        self.e.cmd({"cmd": "greet"})
        self.assertEqual(self.e.b.state_dict()["sequence"], "greet")

    def test_no_double_start_across_sequences(self):
        e = self.e
        self.assertTrue(e.cmd({"cmd": "bow"})[0])
        for c in ("bow", "look", "greet"):
            self.assertEqual(e.cmd({"cmd": c}), (False, "bow running"))
        self.assertFalse(e.cmd({"cmd": "move", "motor": "A", "dir": "F", "sec": 1})[0])
        self.assertEqual(e.sent(), ["BOW"])
        self.assertTrue(e.cmd({"cmd": "stop"})[0])      # stop だけ通す
        self.assertEqual(e.sent(), ["BOW", "GS"])
        self.assertEqual(e.b.state_dict()["last_reject"], "bow running (only stop is accepted)")

    def test_look_blocks_greet(self):
        e = self.e
        e.cmd({"cmd": "look"})
        self.assertEqual(e.cmd({"cmd": "greet"}), (False, "look running"))

    def test_send_failure_clears_sequence(self):
        e = self.e
        e.ser.fail_write = True
        self.assertFalse(e.cmd({"cmd": "look"})[0])
        self.assertEqual(e.b.state_dict()["sequence"], "")

    def test_unrequested_gstart_reports_greet(self):
        self.e.ser.feed("GSTART")
        self.e.b.step()
        self.assertEqual(self.e.b.state_dict()["sequence"], "greet")


ST_RUN = ("ST fw=arm_unified mode=BOUNCE state=RUN dir=HOME pwm=100 home=0 far=0 cnt=0 ang=0.00 "
          "homed=0 bounces=2 err=NONE run=ALT altcycles=3 altpause=250 lspeed=100 rspeed=90 rstate=RUN rdir=FAR rpwm=90 proto=2")


class ArmThroughHeadNodeTest(unittest.TestCase):
    """主Uno1本のシリアルで、腕(arm_protocol v2)と頭を、行の先頭語で振り分ける。"""

    def setUp(self):
        self.e = Env(arm_enabled=True, watchdog_ms=1500, heartbeat_hz=2.0, silence_sec=0, poll_sec=0)
        self.e.connect()
        self.e.b.step()

    def test_handshake_with_arm_only_pong(self):
        e = Env(arm_enabled=True)
        e.answer = False
        orig = e.b.opener

        def opener(p, b):
            s = orig(p, b)
            s.feed("PONG proto=2")
            return s
        e.b.opener = opener
        self.assertTrue(e.connect())
        self.assertEqual(e.b.arm.proto, 2)
        # 接続時の初期化は arm_serial_node と同じ
        self.assertIn("PING", e.ser.written)
        self.assertIn("WDOG 1500", e.ser.written)
        self.assertIn("STATUS", e.ser.written)

    def test_arm_disabled_does_not_send_arm_init(self):
        e = Env()
        e.connect()
        self.assertNotIn("PING", e.ser.written)
        self.assertNotIn("WDOG 1500", e.ser.written)
        self.assertEqual(e.b.handle_arm_command({"cmd": "home"}), (False, "arm disabled"))

    def test_init_sequence_after_connect(self):
        w = self.e.ser.written
        self.assertIn("PING", w)
        self.assertLess(w.index("WDOG 1500"), w.index("STATUS"))

    def test_st_line_goes_to_arm_state_and_head_lines_to_head(self):
        e = self.e
        e.ser.feed(ST_RUN)
        e.ser.feed("OK START ALT")
        e.ser.feed("EVT BOUNCE n=4")
        e.ser.feed("AST state=FWD pwm=20 rem=1.8")
        e.ser.feed("GSTART")
        e.b.step()
        a = e.b.arm_state_dict()
        self.assertTrue(a["connected"])
        self.assertEqual(a["state"], "RUN")
        self.assertEqual(a["run"], "ALT")
        self.assertEqual(a["altcycles"], 3)
        self.assertEqual(a["right"]["speed"], 90)
        self.assertEqual(a["last_response"], "OK START ALT")
        self.assertEqual(a["last_event"], "BOUNCE n=4")
        self.assertEqual(a["proto"], 2)
        h = e.b.state_dict()
        self.assertEqual(h["a_state"], "FWD")
        self.assertTrue(h["greet_running"])
        self.assertNotIn("state", {k for k in h if k == "state"})      # 腕のキーは頭の state に混ざらない
        # 同じキー集合(arm_serial_node の state と同じ)
        from nokosahen_core.arm_serial_node import ArmBridge
        self.assertEqual(set(a), set(ArmBridge().state_dict()))

    def test_long_st_line_is_not_dropped(self):
        e = self.e
        long_line = ST_RUN + " " + " ".join(f"x{i}=1" for i in range(30))   # 256文字を超える
        self.assertGreater(len(long_line), 256)
        self.assertLessEqual(len(long_line), 512)
        e.ser.feed(long_line)
        e.b.step()
        self.assertEqual(e.b.arm_state_dict()["run"], "ALT")

    def test_arm_command_sends_same_line_as_arm_serial_node(self):
        e = self.e
        cases = [({"cmd": "start", "target": "ALT"}, "START ALT"), ({"cmd": "stop"}, "STOP ALL"),
                 ({"cmd": "speed", "target": "R", "pwm": 90}, "SPEED R 90"), ({"cmd": "goto", "deg": 12.5}, "GOTO 12.50"),
                 ({"cmd": "home"}, "HOME")]
        for cmd, line in cases:
            self.assertEqual(e.b.handle_arm_command_json(json.dumps(cmd)), (True, line))
        self.assertEqual(e.sent()[-5:], [l for _, l in cases])

    def test_arm_command_validation_rejects(self):
        e = self.e
        n = len(e.ser.written)
        self.assertFalse(e.b.handle_arm_command_json("{bad")[0])
        self.assertFalse(e.b.handle_arm_command({"cmd": "start", "target": "X"})[0])
        self.assertFalse(e.b.handle_arm_command({"cmd": "speed", "target": "L", "pwm": 999})[0])
        self.assertEqual(len(e.ser.written), n)

    def test_heartbeat(self):
        e = self.e
        e.t += 0.6
        e.b.step()
        self.assertIn("HB", e.ser.written)
        n = e.ser.written.count("HB")
        e.b.step()   # 周期の間は重ねて送らない(時計は read ごとに 0.01 s だけ進む)
        self.assertEqual(e.ser.written.count("HB"), n)

    def test_no_heartbeat_when_arm_disabled(self):
        e = Env(silence_sec=0, poll_sec=0)
        e.connect()
        e.t += 5
        e.b.step()
        self.assertNotIn("HB", e.ser.written)

    def test_boot_resends_init(self):
        e = self.e
        e.ser.written.clear()
        e.ser.feed("BOOT proto=2")
        e.b.step()
        self.assertIn("WDOG 1500", e.ser.written)
        self.assertIn("STATUS", e.ser.written)

    def test_estop_sends_stop_all_and_gs(self):
        e = self.e
        e.ser.written.clear()
        e.b.emergency_stop()
        self.assertEqual(e.ser.written, ["GS", "STOP ALL"])

    def test_estop_arm_disabled_gs_only(self):
        e = Env()
        e.connect()
        e.ser.written.clear()
        e.b.emergency_stop()
        self.assertEqual(e.ser.written, ["GS"])

    def test_shutdown_sends_both(self):
        e = self.e
        ser = e.ser
        ser.written.clear()
        e.b.shutdown()
        self.assertEqual(ser.written, ["GS", "STOP ALL"])
        self.assertTrue(ser.closed)

    def test_arm_state_connected_follows_link(self):
        e = self.e
        e.ser.fail_write = True
        e.b.send_line("X")
        self.assertFalse(e.b.arm_state_dict()["connected"])


class TestPwmTest(unittest.TestCase):
    """テスト用の速度(2026-12-04): 上限・自動で既定へ戻す・BOOTで戻る・state のキー。時間は偽物。"""

    def make(self, **kw):
        kw.setdefault("poll_sec", 0)
        kw.setdefault("silence_sec", 0)
        e = Env(test_pwm_max=100, test_pwm_revert_sec=300.0, **kw)
        e.connect()
        e.b.step()
        e.ser.written.clear()
        return e

    def dash(self, motor, pwm):
        return {"cmd": "speed", "motor": motor, "pwm": pwm, "via": "dashboard"}

    def test_dashboard_limit_and_zero(self):
        e = self.make()
        self.assertEqual(e.cmd(self.dash("A", 100)), (True, "A SP 100"))
        for bad in (101, 255, 0):
            self.assertFalse(e.cmd(self.dash("A", bad))[0], bad)
        self.assertEqual(e.sent(), ["A SP 100"])

    def test_topic_direct_keeps_0_to_255(self):
        e = self.make()
        self.assertEqual(e.cmd({"cmd": "speed", "motor": "B", "pwm": 255}), (True, "B SP 255"))
        self.assertEqual(e.cmd({"cmd": "speed", "motor": "B", "pwm": 0}), (True, "B SP 0"))
        self.assertFalse(e.cmd({"cmd": "speed", "motor": "B", "pwm": 256})[0])

    def test_state_keys_and_activation(self):
        e = self.make()
        d = e.b.state_dict()
        self.assertEqual((d["test_pwm_active"], d["test_pwm_revert_in"], d["test_pwm_max"]), (False, 0.0, 100))
        self.assertEqual((d["pwm_default_a"], d["pwm_default_b"], d["test_pwm_revert_sec"]), (40, 35, 300.0))
        e.cmd(self.dash("A", 60))
        d = json.loads(json.dumps(e.b.state_dict()))
        self.assertTrue(d["test_pwm_active"])
        self.assertEqual(d["test_pwm_revert_in"], 300.0)
        e.t += 100
        self.assertAlmostEqual(e.b.state_dict()["test_pwm_revert_in"], 200.0, delta=0.1)

    def test_param_clamped(self):
        e = Env(test_pwm_max=0)
        self.assertEqual(e.b.test_pwm_max, 1)
        e = Env(test_pwm_max=999)
        self.assertEqual(e.b.test_pwm_max, 255)

    def test_auto_revert_after_idle_time(self):
        e = self.make()
        e.cmd(self.dash("A", 60))
        e.cmd(self.dash("B", 70))
        e.ser.written.clear()
        e.t += 299
        e.b.step()
        self.assertEqual(e.sent(), [])
        e.t += 2
        e.b.step()
        self.assertEqual(e.sent(), ["A SPF 40", "A SPR 20", "B SP 35"])
        self.assertFalse(e.b.state_dict()["test_pwm_active"])
        e.ser.written.clear()
        e.t += 1000
        e.b.step()
        self.assertEqual(e.sent(), [])   # 戻した後は、くり返さない

    def test_only_overridden_motor_is_reverted(self):
        e = self.make()
        e.cmd(self.dash("A", 60))
        e.ser.written.clear()
        e.t += 301
        e.b.step()
        self.assertEqual(e.sent(), ["A SPF 40", "A SPR 20"])

    def test_motion_and_new_speed_extend_the_time(self):
        e = self.make()
        e.cmd(self.dash("A", 60))
        e.t += 200
        e.cmd({"cmd": "move", "motor": "A", "dir": "R", "sec": 0.5})
        e.t += 200
        e.b.step()
        self.assertNotIn("A SPF 40", e.sent())
        e.cmd(self.dash("A", 70))
        e.t += 200
        e.b.step()
        self.assertNotIn("A SPF 40", e.sent())
        e.t += 101
        e.b.step()
        self.assertIn("A SPF 40", e.sent())

    def test_revert_waits_until_motion_finished(self):
        e = self.make()
        e.cmd(self.dash("A", 60))
        e.ser.feed("AST state=REV pwm=60 rem=1.0")
        e.b.step()
        e.t += 400
        e.b.step()
        self.assertNotIn("A SPF 40", e.sent())
        self.assertTrue(e.b.state_dict()["test_pwm_active"])
        self.assertEqual(e.b.state_dict()["test_pwm_revert_in"], 0.0)
        e.ser.feed("AST state=STOP pwm=60 rem=0.0")
        e.b.step()
        e.b.step()
        self.assertIn("A SPF 40", e.sent())
        self.assertFalse(e.b.state_dict()["test_pwm_active"])

    def test_revert_waits_while_greet_running(self):
        e = self.make()
        e.cmd(self.dash("A", 60))
        e.b.test_pwm_revert_sec = 10.0
        e.cmd(self.dash("A", 60))   # 10秒で戻る設定にして、あいさつ(最大30秒)の最中に期限が来る
        e.cmd({"cmd": "greet"})
        e.t += 15
        e.b.step()
        self.assertNotIn("A SPF 40", e.sent())
        e.ser.feed("GEND done")
        e.b.step()
        e.b.step()
        self.assertIn("A SPF 40", e.sent())

    def test_setting_default_value_ends_test_mode(self):
        e = self.make()
        e.cmd(self.dash("A", 60))
        e.cmd(self.dir_cmd("A", 40, "F")); e.cmd(self.dir_cmd("A", 20, "R"))
        self.assertFalse(e.b.state_dict()["test_pwm_active"])
        e.ser.written.clear()
        e.t += 400
        e.b.step()
        self.assertEqual(e.sent(), [])

    def test_dashboard_speed_rejected_while_motor_running(self):
        e = self.make()
        e.ser.feed("BST state=FWD pwm=35 out=1 rem=1.0 start=0 end=0 flags=0 seq=1 res=0")
        e.b.step()
        self.assertFalse(e.cmd(self.dash("B", 50))[0])
        self.assertEqual(e.sent(), [])

    def test_speed_reset_sends_both_defaults(self):
        e = self.make()
        e.cmd(self.dash("A", 60))
        e.ser.written.clear()
        self.assertEqual(e.cmd({"cmd": "speed_reset"})[0], True)
        self.assertEqual(e.sent(), ["A SPF 40", "A SPR 20", "B SP 35"])
        self.assertFalse(e.b.state_dict()["test_pwm_active"])

    def test_speed_reset_rejected_when_busy_or_disconnected(self):
        e = self.make()
        e.cmd({"cmd": "greet"})
        e.ser.written.clear()
        self.assertFalse(e.cmd({"cmd": "speed_reset"})[0])
        self.assertEqual(e.sent(), [])
        e2 = Env()
        self.assertEqual(e2.cmd({"cmd": "speed_reset"}), (False, "not connected"))

    def test_boot_and_ready_reset_without_sending(self):
        e = self.make(arm_enabled=True)
        e.cmd(self.dash("A", 60))
        e.ser.written.clear()
        e.ser.feed("BOOT proto=2")
        e.b.step()
        self.assertFalse(e.b.state_dict()["test_pwm_active"])
        self.assertFalse([w for w in e.sent() if w.startswith(("A SP", "B SP"))])
        e.cmd(self.dash("B", 70))
        e.ser.written.clear()
        e.ser.feed("i2c_master_bridge ready (H=help)")
        e.b.step()
        self.assertFalse(e.b.state_dict()["test_pwm_active"])
        e.t += 400
        e.b.step()
        self.assertFalse([w for w in e.sent() if w.startswith(("A SP", "B SP"))])

    def dir_cmd(self, motor, pwm, d):
        return {"cmd": "speed", "motor": motor, "pwm": pwm, "dir": d, "via": "dashboard"}

    def test_one_shot_pwm_move(self):
        e = self.make()
        self.assertEqual(e.cmd({"cmd": "move", "motor": "A", "dir": "F", "sec": 1.5, "pwm": 40}), (True, "A FT 1.5 40"))
        self.assertEqual(e.cmd({"cmd": "move", "motor": "B", "dir": "R", "sec": 1.0, "pwm": 255}), (True, "B RT 1.0 255"))   # トピック直送は 255 まで
        self.assertFalse(e.cmd({"cmd": "move", "motor": "A", "dir": "F", "sec": 1.0, "pwm": 0})[0])
        self.assertFalse(e.b.state_dict()["test_pwm_active"])   # 設定した速度ではないので、自動復帰の対象外
        e.ser.written.clear()
        e.t += 1000
        e.b.step()
        self.assertEqual(e.sent(), [])

    def test_one_shot_pwm_dashboard_limits(self):
        e = self.make()
        dm = {"cmd": "move", "motor": "A", "dir": "R", "sec": 1.0, "via": "dashboard"}
        self.assertEqual(e.cmd(dict(dm, pwm=100)), (True, "A RT 1.0 100"))
        for bad in (101, 255, 0):
            self.assertFalse(e.cmd(dict(dm, pwm=bad))[0], bad)
        self.assertEqual(e.cmd(dict(dm)), (True, "A RT 1.0"))   # pwm なしは従来どおり
        e.ser.feed("AST state=REV pwm=20 pwm_r=20 out=20 rem=1.0 start=0 end=0 flags=0 seq=1 res=0")
        e.b.step()
        self.assertFalse(e.cmd(dict(dm, pwm=50))[0])             # 動作中は拒否
        self.assertEqual(e.sent(), ["A RT 1.0 100", "A RT 1.0"])

    def test_directional_speed_lines(self):
        e = self.make()
        self.assertEqual(e.cmd(self.dir_cmd("A", 40, "F")), (True, "A SPF 40"))
        self.assertEqual(e.cmd(self.dir_cmd("A", 50, "R")), (True, "A SPR 50"))
        self.assertEqual(e.sent(), ["A SPF 40", "A SPR 50"])
        self.assertFalse(e.cmd(self.dir_cmd("B", 40, "F"))[0])      # B は方向別ではない
        self.assertFalse(e.cmd(self.dir_cmd("A", 101, "R"))[0])     # 上限は方向別でも同じ
        self.assertEqual(e.sent(), ["A SPF 40", "A SPR 50"])

    def test_directional_auto_revert_per_direction(self):
        e = self.make()
        e.cmd(self.dir_cmd("A", 60, "F"))
        e.ser.written.clear()
        e.t += 301
        e.b.step()
        self.assertEqual(e.sent(), ["A SPF 40"])                    # のけぞりだけ戻す
        e.cmd(self.dir_cmd("A", 50, "R"))
        e.cmd(self.dash("B", 70))
        e.ser.written.clear()
        e.t += 301
        e.b.step()
        self.assertEqual(e.sent(), ["A SPR 20", "B SP 35"])         # お辞儀とBを戻す

    def test_both_directions_override_reverts_with_single_sp(self):
        e = self.make()
        e.cmd(self.dash("A", 60))                                    # 方向なし = 両方向
        e.cmd(self.dir_cmd("A", 40, "F"))                            # のけぞりだけ既定に戻した
        self.assertTrue(e.b.state_dict()["test_pwm_active"])
        e.ser.written.clear()
        e.t += 301
        e.b.step()
        self.assertEqual(e.sent(), ["A SPR 20"])
        e2 = self.make()
        e2.cmd(self.dir_cmd("A", 30, "F"))
        e2.cmd(self.dir_cmd("A", 40, "F"))                           # 既定に戻したので、テスト用の速度ではなくなる
        self.assertFalse(e2.b.state_dict()["test_pwm_active"])

    def test_speed_reset_covers_both_a_directions(self):
        e = self.make()
        e.cmd(self.dir_cmd("A", 40, "R"))
        e.ser.written.clear()
        self.assertTrue(e.cmd({"cmd": "speed_reset"})[0])
        self.assertEqual(e.sent(), ["A SPF 40", "A SPR 20", "B SP 35"])
        self.assertFalse(e.b.state_dict()["test_pwm_active"])

    def test_state_has_directional_pwm_keys(self):
        e = self.make()
        d = e.b.state_dict()
        self.assertEqual((d["a_pwm_f"] == d["a_pwm"], d["a_pwm_r"], d["pwm_default_a_f"], d["pwm_default_a_r"], d["pwm_default_a"]), (True, 0, 40, 20, 40))
        e.ser.feed("AST state=STOP pwm=30 pwm_r=45 out=0 rem=0.0 start=0 end=0 flags=0 seq=1 res=0")
        e.b.step()
        d = e.b.state_dict()
        self.assertEqual((d["a_pwm"], d["a_pwm_f"], d["a_pwm_r"]), (30, 30, 45))
        e.ser.feed("AST state=STOP pwm=20 rem=0.0")                  # 古い形式(pwm_r なし)でも壊れない
        e.b.step()
        d = e.b.state_dict()
        self.assertEqual((d["a_pwm"], d["a_pwm_f"], d["a_pwm_r"]), (20, 20, 45))
        e.ser.feed("BST state=STOP pwm=35 pwm_r=99 out=0 rem=0.0 start=0 end=0 flags=0 seq=1 res=0")
        e.b.step()
        self.assertEqual(e.b.state_dict()["b_pwm"], 35)

    def test_node_declares_parameters(self):
        src = NodeSourceTest.src
        for s in ('d("test_pwm_max", 100)', 'd("test_pwm_revert_sec", 300.0)', 'test_pwm_max=int(g("test_pwm_max"))'):
            self.assertIn(s, src)


class NodeSourceTest(unittest.TestCase):
    """ROS側の薄い接続部は、rclpy が無い環境でも、ソースで確認する。"""
    src = (Path(__file__).resolve().parents[1] / "nokosahen_core" / "head_serial_node.py").read_text(encoding="utf-8")

    def test_topics_and_default_port(self):
        for s in ('"/nokosahen/head/state"', '"/nokosahen/head/command"', '"/nokosahen/soft_estop"', 'd("port", "")',
                  '"/nokosahen/arm/state"', '"/nokosahen/arm/command"', 'd("arm_enabled", True)'):
            self.assertIn(s, self.src)

    def test_log_severity_is_not_switched_at_one_call_site(self):
        # rclpy は、1つの呼び出し箇所で重大度を切り替えるとクラッシュする。重大度ごとに別の呼び出し箇所にする
        for s in ("log.warning(m)", "log.error(m)", "log.info(m)"):
            self.assertEqual(self.src.count(s), 1, s)
        self.assertNotIn("getattr(log", self.src)

    def test_default_opener_is_callable(self):
        self.assertTrue(callable(default_opener))


if __name__ == "__main__":
    unittest.main()


class SocketUrlTest(unittest.TestCase):
    """port が socket:// のとき default_opener は serial_for_url で開く。偽サーバーで、接続・読み書き・切断・再接続(2026-12-04追加)。"""

    def _server(self):
        import socket
        srv = socket.socket()
        srv.bind(("127.0.0.1", 0))
        srv.listen(2)
        srv.settimeout(3)
        return srv

    def test_connect_rw_disconnect_reconnect(self):
        try:
            import serial  # noqa: F401
        except ImportError:
            self.skipTest("pyserial なし")
        srv = self._server()
        url = f"socket://127.0.0.1:{srv.getsockname()[1]}"
        logs = []
        br = HeadBridge(opener=default_opener, port=url, silence_sec=0.0, reconnect_sec=0.0, handshake_sec=3.0,
                        arm_enabled=False, log=lambda lv, m: logs.append(m))
        conns = []

        def serve():
            c, _ = srv.accept()
            conns.append(c)
            c.settimeout(0.2)
            end = time.time() + 3
            while time.time() < end:
                try:
                    d = c.recv(100)
                except OSError:
                    continue
                if not d:
                    return
                if b"AP" in d:
                    c.sendall((AST_STOP + "\n").encode())
        import threading
        import time
        t = threading.Thread(target=serve, daemon=True)
        t.start()
        br.step()
        self.assertTrue(br.connected)
        self.assertEqual(br.state_dict()["a_state"], "STOP")
        conns[0].close()          # 切断 -> 読み取りで検出
        t.join(4)
        for _ in range(20):
            br.step()
            if not br.connected:
                break
        self.assertFalse(br.connected)
        t2 = threading.Thread(target=serve, daemon=True)
        t2.start()                # 再接続
        for _ in range(20):
            br.step()
            if br.connected:
                break
        self.assertTrue(br.connected)
        br.shutdown()
        srv.close()
