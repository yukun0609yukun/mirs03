"""arm_protocol の純粋関数のテスト(ROS・pyserial不要)。"""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from nokosahen_core import arm_protocol as P  # noqa: E402

ST = ("ST fw=arm_unified mode=BOUNCE state=RUN dir=HOME pwm=100 home=0 far=1 cnt=7 ang=12.50 "
      "homed=1 bounces=3 err=NONE wd=1500")


class ParseStatusTest(unittest.TestCase):
    def test_normal(self):
        d = P.parse_status_line(ST)
        self.assertEqual(d["fw"], "arm_unified")
        self.assertEqual(d["state"], "RUN")
        self.assertEqual(d["pwm"], 100)
        self.assertIsInstance(d["pwm"], int)
        self.assertEqual(d["cnt"], 7)
        self.assertEqual(d["bounces"], 3)
        self.assertEqual(d["wd"], 1500)
        self.assertAlmostEqual(d["ang"], 12.5)
        self.assertIs(d["home"], False)
        self.assertIs(d["far"], True)
        self.assertIs(d["homed"], True)
        self.assertEqual(d["err"], "NONE")

    def test_missing_keys_are_absent(self):
        d = P.parse_status_line("ST mode=MECH state=IDLE")
        self.assertEqual(d, {"mode": "MECH", "state": "IDLE"})

    def test_invalid_values(self):
        for bad in ("ST pwm=abc", "ST home=2", "ST ang=nan", "ST ang=inf", "ST cnt=1.5", "ST pwm=",
                    "ST garbage", "ST", "ST   "):
            self.assertIsNone(P.parse_status_line(bad), bad)

    def test_not_status(self):
        for s in ("OK STOP", "", "# ST x=1", None, 5, "STX pwm=1"):
            self.assertIsNone(P.parse_status_line(s), s)


class ClassifyTest(unittest.TestCase):
    def test_kinds(self):
        cases = {
            ST: "ST", "OK STOP": "OK", "OK": "OK", "ERR WRONG_MODE": "ERR", "EVT BOUNCE n=4": "EVT",
            "PONG fw=arm_unified proto=1": "PONG", "BOOT fw=arm_unified proto=1": "BOOT",
            "# 日本語の説明": "COMMENT", "hello": "UNKNOWN", "": "UNKNOWN", "OKAY": "UNKNOWN",
        }
        for line, kind in cases.items():
            self.assertEqual(P.classify_line(line), kind, line)
        self.assertEqual(P.classify_line(None), "UNKNOWN")
        self.assertEqual(P.line_rest("EVT BOUNCE n=4"), "BOUNCE n=4")
        self.assertEqual(P.line_rest("OK"), "")


class BuildCommandTest(unittest.TestCase):
    def test_good(self):
        b = P.build_command
        self.assertEqual(b({"cmd": "start"}), "START\n")
        self.assertEqual(b({"cmd": "stop"}), "STOP ALL\n")
        self.assertEqual(b({"cmd": "home"}), "HOME\n")
        self.assertEqual(b({"cmd": "goto", "deg": 45.0}), "GOTO 45.00\n")
        self.assertEqual(b({"cmd": "goto", "deg": -10}), "GOTO -10.00\n")
        self.assertEqual(b({"cmd": "jog", "dir": "+"}), "JOG +\n")
        self.assertEqual(b({"cmd": "jog", "dir": "-"}), "JOG -\n")
        self.assertEqual(b({"cmd": "speed", "pwm": 120}), "SPEED 120\n")
        self.assertEqual(b({"cmd": "speed", "pwm": 0}), "SPEED 0\n")
        self.assertEqual(b({"cmd": "speed", "pwm": 255}), "SPEED 255\n")
        self.assertEqual(b({"cmd": "mode", "mode": "bounce"}), "MODE BOUNCE\n")
        self.assertEqual(b({"cmd": "mode", "mode": "mech"}), "MODE MECH\n")

    def test_rejected(self):
        bad = [
            None, [], "start", {}, {"cmd": "fly"}, {"cmd": 1},
            {"cmd": "goto"}, {"cmd": "goto", "deg": "45"}, {"cmd": "goto", "deg": math.nan},
            {"cmd": "goto", "deg": math.inf}, {"cmd": "goto", "deg": True}, {"cmd": "goto", "deg": None},
            {"cmd": "jog"}, {"cmd": "jog", "dir": "up"}, {"cmd": "jog", "dir": "+-"},
            {"cmd": "speed"}, {"cmd": "speed", "pwm": -1}, {"cmd": "speed", "pwm": 256},
            {"cmd": "speed", "pwm": 12.5}, {"cmd": "speed", "pwm": "100"}, {"cmd": "speed", "pwm": True},
            {"cmd": "mode"}, {"cmd": "mode", "mode": "x"}, {"cmd": "mode", "mode": 1},
        ]
        for c in bad:
            self.assertIsNone(P.build_command(c), c)
            self.assertIsNotNone(P.validate_command(c), c)


V2_ST = ST + (" rstate=JOG rdir=FAR rpwm=40 rhome=1 rfar=0 rbounces=5 rerr=LEG_TIMEOUT lspeed=15 rspeed=20 "
              "ldirinv=0 rdirinv=1 run=ALT altcycles=3 altpause=300")


class V2Test(unittest.TestCase):
    def test_parse_v2_status(self):
        d = P.parse_status_line(V2_ST)
        self.assertEqual(d["rstate"], "JOG")
        self.assertEqual(d["rpwm"], 40)
        self.assertIs(d["rhome"], True)
        self.assertIs(d["rfar"], False)
        self.assertEqual(d["rbounces"], 5)
        self.assertEqual(d["rerr"], "LEG_TIMEOUT")
        self.assertEqual((d["lspeed"], d["rspeed"]), (15, 20))
        self.assertIs(d["ldirinv"], False)
        self.assertIs(d["rdirinv"], True)
        self.assertEqual(d["run"], "ALT")
        self.assertEqual((d["altcycles"], d["altpause"]), (3, 300))

    def test_v1_status_has_no_v2_keys(self):
        d = P.parse_status_line(ST)
        self.assertNotIn("rstate", d)
        self.assertNotIn("run", d)

    def test_v2_invalid_values(self):
        for bad in ("ST rdirinv=2", "ST ldirinv=x", "ST rpwm=1.5", "ST altcycles=a", "ST rhome=yes"):
            self.assertIsNone(P.parse_status_line(bad), bad)

    def test_parse_proto(self):
        self.assertEqual(P.parse_proto("PONG fw=arm_unified proto=2"), 2)
        self.assertEqual(P.parse_proto("BOOT fw=arm_unified proto=2"), 2)
        for bad in ("PONG fw=x", "PONG proto=x", "PONG proto=0", "ST proto=2", "OK proto=2", None):
            self.assertIsNone(P.parse_proto(bad), bad)

    def test_classify_new_events(self):
        for line in ("EVT LIMIT L HOME", "EVT BOUNCE L n=4", "EVT ALT cycle=3", "EVT ERROR L LEG_TIMEOUT",
                     "EVT WDOG_STOP"):
            self.assertEqual(P.classify_line(line), "EVT", line)
        self.assertEqual(P.classify_line("ERR NOT_HOMED"), "ERR")
        self.assertEqual(P.classify_line("PONG fw=arm_unified proto=2"), "PONG")

    def test_build_v2(self):
        b = P.build_command
        n = chr(10)
        cases = [
            ({"cmd": "start", "target": "L"}, "START L"), ({"cmd": "start", "target": "alt"}, "START ALT"),
            ({"cmd": "stop", "target": "r"}, "STOP R"), ({"cmd": "stop", "target": "ALL"}, "STOP ALL"),
            ({"cmd": "speed", "target": "R", "pwm": 15}, "SPEED R 15"), ({"cmd": "speed", "pwm": 9}, "SPEED 9"),
            ({"cmd": "jog", "target": "L", "dir": "+"}, "JOG L +"), ({"cmd": "jog", "target": "R", "dir": "-"}, "JOG R -"),
            ({"cmd": "dirinv", "target": "R", "value": True}, "DIRINV R 1"),
            ({"cmd": "dirinv", "target": "L", "value": False}, "DIRINV L 0"),
            ({"cmd": "save"}, "SAVE"), ({"cmd": "load"}, "LOAD"), ({"cmd": "defaults"}, "DEFAULTS"),
            ({"cmd": "altpause", "ms": 300}, "ALTPAUSE 300"), ({"cmd": "altpause", "ms": 0}, "ALTPAUSE 0"),
            ({"cmd": "altpause", "ms": 5000}, "ALTPAUSE 5000"), ({"cmd": "goto", "deg": 45}, "GOTO 45.00"),
        ]
        for cmd, line in cases:
            self.assertEqual(b(cmd), line + n, cmd)

    def test_reject_v2(self):
        bad = [
            {"cmd": "start", "target": "X"}, {"cmd": "start", "target": None}, {"cmd": "start", "target": 1},
            {"cmd": "stop", "target": "ALT"}, {"cmd": "speed", "target": "ALT", "pwm": 1},
            {"cmd": "speed", "target": "R", "pwm": True}, {"cmd": "speed", "target": "R", "pwm": 1.0},
            {"cmd": "jog", "target": "ALL", "dir": "+"}, {"cmd": "jog", "target": "R"},
            {"cmd": "dirinv", "target": "R"}, {"cmd": "dirinv", "target": "R", "value": 1},
            {"cmd": "dirinv", "target": "R", "value": "true"}, {"cmd": "dirinv", "target": "Z", "value": True},
            {"cmd": "altpause"}, {"cmd": "altpause", "ms": -1}, {"cmd": "altpause", "ms": 5001},
            {"cmd": "altpause", "ms": 1.5}, {"cmd": "altpause", "ms": "5"}, {"cmd": "altpause", "ms": False},
        ]
        for c in bad:
            self.assertIsNone(P.build_command(c), c)
            self.assertIsNotNone(P.validate_command(c), c)


if __name__ == "__main__":
    unittest.main()
