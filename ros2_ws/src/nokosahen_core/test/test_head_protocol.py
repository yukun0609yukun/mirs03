"""head_protocol(頭(首)のシリアルプロトコルの純粋関数)のテスト(2026-12-01追加)。
実行: python -m pytest ros2_ws/src/nokosahen_core/test/test_head_protocol.py"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from nokosahen_core import head_protocol as P  # noqa: E402


class SecondsTest(unittest.TestCase):
    def test_round_to_one_decimal(self):
        for v, want in ((1, 1.0), (1.0, 1.0), (2.5, 2.5), (1.04, 1.0), (1.26, 1.3), (0.1, 0.1), (0.05, 0.1), (30, 30.0), (30.04, 30.0), (29.96, 30.0)):
            self.assertEqual(P.parse_seconds(v), want, v)

    def test_rejects(self):
        for v in (0, 0.04, -1, 30.06, 31, 1e9, float("nan"), float("inf"), "1.0", None, True, False, [1], {}):
            self.assertIsNone(P.parse_seconds(v), v)

    def test_max_sec_limit(self):
        self.assertEqual(P.parse_seconds(5.0, 5.0), 5.0)
        self.assertEqual(P.parse_seconds(5.04, 5.0), 5.0)
        self.assertIsNone(P.parse_seconds(5.1, 5.0))
        self.assertEqual(P.parse_seconds(29, 100.0), 29.0)    # 上限はファームの30秒より大きくできない
        self.assertIsNone(P.parse_seconds(31, 100.0))


class BuildTest(unittest.TestCase):
    def lines(self, cmd, **k):
        return P.build_lines(cmd, **k)

    def test_greet_stop_poll(self):
        self.assertEqual(self.lines({"cmd": "greet"}), ["GREET\n"])
        self.assertEqual(self.lines({"cmd": "bow"}), ["BOW\n"])
        self.assertEqual(self.lines({"cmd": "look"}), ["LOOK\n"])
        self.assertEqual(self.lines({"cmd": "stop"}), ["GS\n"])
        self.assertEqual(self.lines({"cmd": "stop", "motor": "a"}), ["A S\n"])
        self.assertEqual(self.lines({"cmd": "stop", "motor": "B"}), ["B S\n"])
        self.assertEqual(self.lines({"cmd": "poll"}), ["AP\n", "BP\n"])

    def test_move(self):
        self.assertEqual(self.lines({"cmd": "move", "motor": "B", "dir": "F", "sec": 1.0}), ["B FT 1.0\n"])
        self.assertEqual(self.lines({"cmd": "move", "motor": "b", "dir": "r", "sec": 2.5}), ["B RT 2.5\n"])
        self.assertEqual(self.lines({"cmd": "move", "motor": "A", "dir": "R", "sec": 1}), ["A RT 1.0\n"])
        self.assertEqual(self.lines({"cmd": "move", "motor": "A", "dir": "F", "sec": 1.04}), ["A FT 1.0\n"])
        self.assertEqual(self.lines({"cmd": "move", "motor": "A", "dir": "F", "sec": 30}), ["A FT 30.0\n"])

    def test_speed(self):
        self.assertEqual(self.lines({"cmd": "speed", "motor": "A", "pwm": 20}), ["A SP 20\n"])
        self.assertEqual(self.lines({"cmd": "speed", "motor": "b", "pwm": 0}), ["B SP 0\n"])
        self.assertEqual(self.lines({"cmd": "speed", "motor": "B", "pwm": 255}), ["B SP 255\n"])

    def test_move_with_one_shot_pwm(self):
        self.assertEqual(self.lines({"cmd": "move", "motor": "A", "dir": "F", "sec": 1.5, "pwm": 40}), ["A FT 1.5 40\n"])
        self.assertEqual(self.lines({"cmd": "move", "motor": "b", "dir": "r", "sec": 30, "pwm": 255}), ["B RT 30.0 255\n"])
        self.assertLessEqual(len(self.lines({"cmd": "move", "motor": "A", "dir": "R", "sec": 30, "pwm": 255})[0].strip()), 30)
        # pwm なし・None は従来どおり(正規形に pwm が増えない)
        self.assertEqual(self.lines({"cmd": "move", "motor": "A", "dir": "F", "sec": 1.0, "pwm": None}), ["A FT 1.0\n"])
        self.assertEqual(P.normalize_command({"cmd": "move", "motor": "A", "dir": "F", "sec": 1.0}),
                         {"cmd": "move", "motor": "A", "dir": "F", "sec": 1.0})
        for bad in (0, -1, 256, 1.5, "40", True, [40]):
            self.assertIsNone(P.build_lines({"cmd": "move", "motor": "A", "dir": "F", "sec": 1.0, "pwm": bad}), bad)

    def test_speed_with_dir(self):
        self.assertEqual(self.lines({"cmd": "speed", "motor": "A", "dir": "F", "pwm": 30}), ["A SPF 30\n"])
        self.assertEqual(self.lines({"cmd": "speed", "motor": "a", "dir": "r", "pwm": 45}), ["A SPR 45\n"])
        self.assertEqual(self.lines({"cmd": "speed", "motor": "A", "dir": None, "pwm": 20}), ["A SP 20\n"])   # dir なし相当
        self.assertEqual(P.normalize_command({"cmd": "speed", "motor": "A", "dir": " f ", "pwm": 5, "x": 1}),
                         {"cmd": "speed", "motor": "A", "pwm": 5, "dir": "F"})
        # dir なしの正規形は、従来のまま(dir のキーが増えない)
        self.assertEqual(P.normalize_command({"cmd": "speed", "motor": "A", "pwm": 5}), {"cmd": "speed", "motor": "A", "pwm": 5})

    def test_speed_dir_rejected_for_b_and_bad_values(self):
        for c in ({"cmd": "speed", "motor": "B", "dir": "F", "pwm": 30}, {"cmd": "speed", "motor": "B", "dir": "R", "pwm": 30},
                  {"cmd": "speed", "motor": "A", "dir": "X", "pwm": 30}, {"cmd": "speed", "motor": "A", "dir": 1, "pwm": 30},
                  {"cmd": "speed", "motor": "A", "dir": "F", "pwm": 256}):
            self.assertIsNotNone(P.validate_command(c), c)
            self.assertIsNone(P.build_lines(c), c)

    def test_every_line_fits_the_firmware_limit(self):
        # 主は1行30文字まで。最長でも収まる
        self.assertLessEqual(len(self.lines({"cmd": "move", "motor": "A", "dir": "R", "sec": 30})[0].strip()), 30)

    def test_invalid(self):
        bad = [None, [], "greet", {}, {"cmd": "GREET"}, {"cmd": "reboot"}, {"cmd": None}, {"cmd": ["greet"]},
               {"cmd": "stop", "motor": "C"}, {"cmd": "stop", "motor": 1},
               {"cmd": "move"}, {"cmd": "move", "motor": "C", "dir": "F", "sec": 1}, {"cmd": "move", "motor": "A", "dir": "X", "sec": 1},
               {"cmd": "move", "motor": "A", "dir": "F"}, {"cmd": "move", "motor": "A", "dir": "F", "sec": 0},
               {"cmd": "move", "motor": "A", "dir": "F", "sec": 30.5}, {"cmd": "move", "motor": "A", "dir": "F", "sec": "1"},
               {"cmd": "move", "motor": "A", "dir": "F", "sec": float("nan")}, {"cmd": "move", "motor": "A", "dir": "F", "sec": True},
               {"cmd": "move", "motor": "A", "dir": "+", "sec": 1}, {"cmd": "move", "dir": "F", "sec": 1},
               {"cmd": "speed", "motor": "A", "pwm": 256}, {"cmd": "speed", "motor": "A", "pwm": -1}, {"cmd": "speed", "motor": "A", "pwm": 1.5},
               {"cmd": "speed", "motor": "A", "pwm": True}, {"cmd": "speed", "motor": "A"}, {"cmd": "speed", "pwm": 5}]
        for c in bad:
            self.assertIsNotNone(P.validate_command(c) if isinstance(c, dict) else "x", c)
            self.assertIsNone(P.build_lines(c), c)

    def test_manual_limit(self):
        ok = {"cmd": "move", "motor": "A", "dir": "F", "sec": 5.0}
        self.assertEqual(P.build_lines(ok, 5.0), ["A FT 5.0\n"])
        self.assertIsNone(P.build_lines(dict(ok, sec=5.1), 5.0))
        self.assertEqual(P.build_lines(dict(ok, sec=5.1)), ["A FT 5.1\n"])

    def test_continuous_run_is_not_buildable(self):
        for d in ("F", "R", "S", "+", "-"):
            self.assertIsNone(P.build_lines({"cmd": "run", "motor": "A", "dir": d}))
        self.assertIsNone(P.build_lines({"cmd": "raw", "line": "A F"}))

    def test_normalize_drops_extra_keys(self):
        self.assertEqual(P.normalize_command({"cmd": "greet", "x": 1}), {"cmd": "greet"})
        self.assertEqual(P.normalize_command({"cmd": "bow", "x": 1}), {"cmd": "bow"})
        self.assertEqual(P.normalize_command({"cmd": "look", "motor": "A"}), {"cmd": "look"})
        self.assertIsNone(P.validate_command({"cmd": "bow"}))
        self.assertIsNone(P.validate_command({"cmd": "look"}))
        self.assertIsNotNone(P.validate_command({"cmd": "BOW"}))
        self.assertEqual(P.SEQUENCE_CMDS, ("greet", "bow", "look"))
        self.assertEqual(P.normalize_command({"cmd": "move", "motor": "a", "dir": "f", "sec": 1.04, "x": 9}),   # pwm は、いまは正式な任意項目(別のテスト)
                         {"cmd": "move", "motor": "A", "dir": "F", "sec": 1.0})


class ParseTest(unittest.TestCase):
    def test_ast(self):
        d = P.parse_line("AST state=FWD pwm=20 rem=1.8")
        self.assertEqual(d, {"kind": "AST", "state": "FWD", "pwm": 20, "rem": 1.8})
        # 従のお辞儀用の速度(pwm_r)つきの新しい形式も、そのまま通る(pwm はのけぞり用 F)
        d = P.parse_line("AST state=REV pwm=20 pwm_r=35 out=35 rem=1.8 start=0 end=0 flags=0 seq=3 res=0")
        self.assertEqual((d["kind"], d["state"], d["pwm"], d["pwm_r"], d["rem"]), ("AST", "REV", 20, 35, 1.8))
        self.assertEqual(P.parse_line("AST state=STOP pwm=20 rem=0.0")["state"], "STOP")

    def test_bst(self):
        d = P.parse_line("BST state=REV pwm=35 out=35 rem=2.1 start=0 end=1 flags=2 seq=7 res=0")
        self.assertEqual((d["kind"], d["state"], d["pwm"], d["out"], d["rem"], d["end"], d["seq"], d["res"]),
                         ("BST", "REV", 35, 35, 2.1, 1, 7, 0))

    def test_greet_lines(self):
        self.assertEqual(P.parse_line("GSTART"), {"kind": "GSTART"})
        self.assertEqual(P.parse_line("GSTEP 3 B FT 1.5"), {"kind": "GSTEP", "n": 3, "target": "B", "cmd": "FT 1.5"})
        for r in ("done", "abort", "idle"):
            self.assertEqual(P.parse_line("GEND " + r), {"kind": "GEND", "result": r})
        self.assertEqual(P.parse_line("GERR BUSY"), {"kind": "GERR", "msg": "BUSY"})
        self.assertEqual(P.parse_line("GERR SEND_FAILED")["msg"], "SEND_FAILED")

    def test_errors_and_events(self):
        self.assertEqual(P.parse_line("AERR BAD_VALUE"), {"kind": "AERR", "msg": "BAD_VALUE"})
        self.assertEqual(P.parse_line("BERR READ_FAILED code=0"), {"kind": "BERR", "msg": "READ_FAILED code=0"})
        self.assertEqual(P.parse_line("AEND timed stop"), {"kind": "AEND", "msg": "timed stop"})
        self.assertEqual(P.parse_line("AWD watchdog stop (no A/AP from PC for 1500ms)")["kind"], "AWD")
        self.assertEqual(P.parse_line("AOK"), {"kind": "AOK"})
        self.assertEqual(P.parse_line("BOK"), {"kind": "BOK"})
        self.assertEqual(P.parse_line("i2c_master_bridge ready (H=help)"), {"kind": "READY"})

    def test_unknown_and_broken_are_ignored(self):
        for line in (None, 5, "", "   ", "hello", "H", "BSCAN found 0x08", "B FT 1.0", "XST state=1", "ast state=STOP",
                     "AST", "AST pwm=20", "AST state=STOP pwm=abc", "AST state=STOP rem=nan", "AST state=", "AST junk",
                     "GSTEP", "GSTEP x B FT 1", "GSTEP 1 C FT 1", "GSTEP 1 B", "GEND", "GEND maybe", "BST state=FWD pwm=1 seq=x"):
            self.assertIsNone(P.parse_line(line), line)

    def test_classify(self):
        self.assertEqual(P.classify_line("GEND done"), "GEND")
        self.assertEqual(P.classify_line("zzz"), "UNKNOWN")


if __name__ == "__main__":
    unittest.main()
