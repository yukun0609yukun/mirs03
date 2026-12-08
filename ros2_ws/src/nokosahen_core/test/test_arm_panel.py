"""管理画面(PC版)の「腕(モーター)」カードのテスト(2026-11-20追加)。

- ArmController: コマンドの検証(各cmdの正常・不正・範囲外)、発行されるJSON(ROSのパブリッシャは替え玉)、状態(未受信/古い/正常)
- 実サーバー(make_dashboard_handler)でのAPI: GET /api/arm/state、POST /api/arm/command
  権限(guest 403、operatorは arm.control が無いと403・stopは通る、付与後は通る、adminは通る)、緊急停止中は stop 以外 409、1リクエストで発行は1回
- 画面: HTMLにカードと各ボタンのidがある、スクリプトが node --check を通る

実行: python -m pytest ros2_ws/src/nokosahen_core/test/test_arm_panel.py
"""
import json
import re
import shutil
import subprocess
import sys
import tempfile
import types
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import test_account_roles_http as T  # noqa: E402  (スタブ・偽サーバー・HTTPの補助を共用。テストクラスはimportしない)
import test_dashboard_layout as L  # noqa: E402

from nokosahen_core import dashboard_common as dc  # noqa: E402
from nokosahen_core import roles  # noqa: E402

NODE = shutil.which("node")


class FakeNode:
    def __init__(self):
        self.published = []
        self.subs = {}
        self.pubs = {}

    def create_publisher(self, typ, topic, qos):
        node = self

        class Pub:
            def publish(self, msg):
                node.published.append((topic, msg.data))

        self.pubs[topic] = Pub()
        return self.pubs[topic]

    def create_subscription(self, typ, topic, cb, qos):
        self.subs[topic] = (cb, qos)

    def create_timer(self, *a, **k):
        return None


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


STATE = {"stamp": 1.0, "connected": True, "fw": "arm_unified", "mode": "BOUNCE", "state": "RUN", "dir": "HOME", "pwm": 100,
         "home": False, "far": False, "cnt": 0, "ang_deg": 0.0, "homed": False, "bounces": 3, "err": "NONE",
         "last_response": "OK STOP", "last_event": "BOUNCE n=4"}


SIDE = {"state": "IDLE", "dir": "HOME", "pwm": 0, "home": True, "far": False, "bounces": 0, "err": "NONE", "speed": 15, "dirinv": False}
STATE_V2 = dict(STATE, proto=2, run="NONE", altcycles=0, altpause=200,
                left=dict(SIDE), right=dict(SIDE, state="RUN", speed=40, dirinv=True))


def feed(node, state):
    cb, _ = node.subs[dc.ArmController.STATE_TOPIC]
    cb(types.SimpleNamespace(data=json.dumps(state)))


class ValidateTest(unittest.TestCase):
    v = staticmethod(dc.ArmController.validate)

    def ok(self, data, expect):
        cmd, why = self.v(data)
        self.assertEqual((cmd, why), (expect, ""))

    def bad(self, data):
        cmd, why = self.v(data)
        self.assertIsNone(cmd, data)
        self.assertTrue(why)

    def test_simple_commands(self):
        for c in ("start", "stop", "home"):
            self.ok({"cmd": c}, {"cmd": c})
            self.ok({"cmd": c, "junk": 1}, {"cmd": c})  # 余計な項目は発行に含めない

    def test_unknown_or_malformed(self):
        for d in (None, [], "start", {}, {"cmd": "reboot"}, {"cmd": ""}, {"cmd": None}, {"cmd": ["start"]}, {"cmd": 1}, {"cmd": "START"}):
            self.bad(d)

    def test_goto(self):
        self.ok({"cmd": "goto", "deg": 45}, {"cmd": "goto", "deg": 45.0})
        self.ok({"cmd": "goto", "deg": -360}, {"cmd": "goto", "deg": -360.0})
        self.ok({"cmd": "goto", "deg": 360.0}, {"cmd": "goto", "deg": 360.0})
        for deg in (361, -361, 1e9, float("nan"), float("inf"), "45", None, True, [1], {}):
            self.bad({"cmd": "goto", "deg": deg})
        self.bad({"cmd": "goto"})

    def test_jog(self):
        self.ok({"cmd": "jog", "dir": "+"}, {"cmd": "jog", "dir": "+"})
        self.ok({"cmd": "jog", "dir": "-"}, {"cmd": "jog", "dir": "-"})
        for d in ("", "up", "++", None, 1, ["+"]):
            self.bad({"cmd": "jog", "dir": d})
        self.bad({"cmd": "jog"})

    def test_speed(self):
        self.ok({"cmd": "speed", "pwm": 0}, {"cmd": "speed", "pwm": 0})
        self.ok({"cmd": "speed", "pwm": 255}, {"cmd": "speed", "pwm": 255})
        for p in (-1, 256, 100.5, "100", None, True, False, float("nan"), [100]):
            self.bad({"cmd": "speed", "pwm": p})
        self.bad({"cmd": "speed"})

    def test_mode(self):
        self.ok({"cmd": "mode", "mode": "bounce"}, {"cmd": "mode", "mode": "bounce"})
        self.ok({"cmd": "mode", "mode": "mech"}, {"cmd": "mode", "mode": "mech"})
        for m in ("BOUNCE", "", "other", None, 1):
            self.bad({"cmd": "mode", "mode": m})


class ValidateV2Test(ValidateTest):
    """左右2モーターの追加分(ValidateTestのv1の検証も、そのまま引き継いで再実行される)"""

    def test_start_targets(self):
        for t, want in (("L", "L"), ("R", "R"), ("ALT", "ALT"), ("l", "L"), ("r", "R"), ("alt", "ALT"), ("Alt", "ALT"), (" r ", "R")):
            self.ok({"cmd": "start", "target": t}, {"cmd": "start", "target": want})
        for t in ("ALL", "X", "", None, 1, True, ["L"], {}, "LR"):
            self.bad({"cmd": "start", "target": t})

    def test_stop_targets(self):
        for t, want in (("L", "L"), ("R", "R"), ("ALL", "ALL"), ("all", "ALL"), ("l", "L")):
            self.ok({"cmd": "stop", "target": t}, {"cmd": "stop", "target": want})
        for t in ("ALT", "X", "", None, 0, ["ALL"]):
            self.bad({"cmd": "stop", "target": t})

    def test_speed_jog_targets(self):
        self.ok({"cmd": "speed", "target": "r", "pwm": 40}, {"cmd": "speed", "target": "R", "pwm": 40})
        self.ok({"cmd": "jog", "target": "L", "dir": "-"}, {"cmd": "jog", "target": "L", "dir": "-"})
        for c, extra in (("speed", {"pwm": 1}), ("jog", {"dir": "+"})):
            for t in ("ALL", "ALT", "X", None, 1):
                self.bad(dict({"cmd": c, "target": t}, **extra))
        self.bad({"cmd": "speed", "target": "R", "pwm": 256})
        self.bad({"cmd": "jog", "target": "R", "dir": "x"})

    def test_dirinv(self):
        self.ok({"cmd": "dirinv", "target": "l", "value": True}, {"cmd": "dirinv", "target": "L", "value": True})
        self.ok({"cmd": "dirinv", "target": "R", "value": False}, {"cmd": "dirinv", "target": "R", "value": False})
        for v in (1, 0, "true", None, [], "false"):
            self.bad({"cmd": "dirinv", "target": "L", "value": v})
        self.bad({"cmd": "dirinv", "target": "L"})
        self.bad({"cmd": "dirinv", "value": True})  # 対象は必須
        self.bad({"cmd": "dirinv", "target": "ALL", "value": True})

    def test_altpause(self):
        for ms in (0, 5000, 250):
            self.ok({"cmd": "altpause", "ms": ms}, {"cmd": "altpause", "ms": ms})
        for ms in (-1, 5001, 1.5, "100", None, True, False, float("nan"), [1]):
            self.bad({"cmd": "altpause", "ms": ms})
        self.bad({"cmd": "altpause"})

    def test_no_arg_commands(self):
        for c in ("save", "load", "defaults", "home"):
            self.ok({"cmd": c}, {"cmd": c})
            self.ok({"cmd": c, "target": "R", "x": 1}, {"cmd": c})  # 対象は意味が無いので発行に含めない

    def test_all_twelve_cmds(self):
        self.assertEqual(set(dc.ArmController.CMDS), {"start", "stop", "home", "goto", "jog", "speed", "mode", "dirinv", "save", "load", "defaults", "altpause"})
        self.assertEqual(len(dc.ArmController.CMDS), 12)

    def test_cmd_is_case_sensitive(self):
        for c in ("Start", "STOP", "Save", "DIRINV"):
            self.bad({"cmd": c})


class ControllerTest(unittest.TestCase):
    def make(self):
        self.node, self.clock = FakeNode(), Clock()
        self.arm = dc.ArmController(self.node, clock=self.clock)

    def test_topics_and_qos(self):
        self.make()
        self.assertIn(dc.ArmController.COMMAND_TOPIC, self.node.pubs)
        self.assertEqual(dc.ArmController.COMMAND_TOPIC, "/nokosahen/arm/command")
        self.assertEqual(dc.ArmController.STATE_TOPIC, "/nokosahen/arm/state")
        qos = self.node.subs[dc.ArmController.STATE_TOPIC][1]
        if not isinstance(qos, int):  # rclpyがある環境: transient_local depth 1
            self.assertEqual(qos.depth, 1)
            self.assertEqual(qos.durability.name, "TRANSIENT_LOCAL")

    def test_send_publishes_json(self):
        self.make()
        self.arm.send({"cmd": "goto", "deg": 45.0})
        self.assertEqual(len(self.node.published), 1)
        topic, data = self.node.published[0]
        self.assertEqual(topic, "/nokosahen/arm/command")
        self.assertEqual(json.loads(data), {"cmd": "goto", "deg": 45.0})

    def test_status_never_received(self):
        self.make()
        s = self.arm.status()
        self.assertTrue(s["stale"])
        self.assertFalse(s["configured"])
        self.assertIsNone(s["age_s"])

    def test_status_fresh_then_stale(self):
        self.make()
        feed(self.node, STATE)
        s = self.arm.status()
        self.assertFalse(s["stale"])
        self.assertTrue(s["configured"])
        self.assertEqual((s["state"], s["mode"], s["bounces"]), ("RUN", "BOUNCE", 3))
        self.clock.t += 3.0
        self.assertFalse(self.arm.status()["stale"])  # ちょうど3秒はまだ新しい
        self.clock.t += 0.5
        s = self.arm.status()
        self.assertTrue(s["stale"])
        self.assertFalse(s["configured"])
        self.assertEqual(s["state"], "RUN")  # 最後の値は残る(画面は stale を見て不明にする)

    def test_status_v1_has_no_left_right(self):
        self.make()
        feed(self.node, STATE)
        s = self.arm.status()
        self.assertNotIn("left", s)
        self.assertNotIn("right", s)

    def test_status_v2_passes_left_right(self):
        self.make()
        feed(self.node, STATE_V2)
        s = self.arm.status()
        self.assertTrue(s["configured"])
        self.assertEqual((s["proto"], s["run"], s["altcycles"], s["altpause"]), (2, "NONE", 0, 200))
        self.assertEqual(s["left"]["speed"], 15)
        self.assertEqual((s["right"]["state"], s["right"]["speed"], s["right"]["dirinv"]), ("RUN", 40, True))

    def test_status_disconnected_is_not_configured(self):
        self.make()
        feed(self.node, dict(STATE, connected=False))
        s = self.arm.status()
        self.assertFalse(s["stale"])
        self.assertFalse(s["configured"])

    def test_garbage_state_ignored(self):
        self.make()
        cb, _ = self.node.subs[dc.ArmController.STATE_TOPIC]
        for raw in ("not json", "[1,2]", "null", ""):
            cb(types.SimpleNamespace(data=raw))
        self.assertTrue(self.arm.status()["stale"])


class ApiBase(T.Base):
    def start_arm(self, perms=None, with_arm=True):
        T.Bridge.posts = []
        T.Pi.posts = []
        self.teleop = T.FakeTeleop()
        self.store = self.make_store(True, perms)
        self.node, self.clock = FakeNode(), Clock()
        self.arm = dc.ArmController(self.node, clock=self.clock) if with_arm else None
        handler = dc.make_dashboard_handler(
            lambda: b"<html></html>", lambda: {}, self.teleop, arm=self.arm,
            auth_username="TL", auth_password="tl-pass", enforce_single_controller=False, account_store=self.store,
            ephemeral=T.eo.EphemeralOverrides(None))
        self.srv, self.port = T.serve(handler)
        self.base = f"http://127.0.0.1:{self.port}"
        self.addCleanup(self._stop)
        self.admin = self.cookie("TL", "tl-pass")
        self.op = self.cookie("kari-op", T.OP_PASSWORD)
        self.guest = self.cookie("guest", "")

    def sent(self):
        return [json.loads(d) for _, d in self.node.published]


class ApiTest(ApiBase):
    def test_state_requires_login_and_guest_can_read(self):
        self.start_arm()
        self.assertEqual(self.call("GET", "/api/arm/state")[0], 401)
        for ck in (self.guest, self.op, self.admin):
            code, d = self.call("GET", "/api/arm/state", ck=ck)
            self.assertEqual(code, 200)
            self.assertTrue(d["stale"])
            self.assertFalse(d["configured"])

    def test_state_fresh_and_stale(self):
        self.start_arm()
        feed(self.node, STATE)
        code, d = self.call("GET", "/api/arm/state", ck=self.guest)
        self.assertEqual(code, 200)
        self.assertFalse(d["stale"])
        self.assertTrue(d["configured"])
        self.assertEqual(d["state"], "RUN")
        self.assertIn("age_s", d)
        self.clock.t += 10
        code, d = self.call("GET", "/api/arm/state", ck=self.guest)
        self.assertTrue(d["stale"])
        self.assertFalse(d["configured"])

    def test_admin_commands_publish_exactly_once(self):
        self.start_arm()
        cases = [{"cmd": "start"}, {"cmd": "stop"}, {"cmd": "home"}, {"cmd": "goto", "deg": 45},
                 {"cmd": "jog", "dir": "+"}, {"cmd": "jog", "dir": "-"}, {"cmd": "speed", "pwm": 120}, {"cmd": "mode", "mode": "mech"}]
        for i, body in enumerate(cases, 1):
            code, d = self.call("POST", "/api/arm/command", body, self.admin)
            self.assertEqual((code, d), (200, {"ok": True}), body)
            self.assertEqual(len(self.node.published), i, body)
        self.assertEqual(self.sent(), [dict(c, deg=float(c["deg"])) if "deg" in c else c for c in cases])
        self.assertTrue(all(t == "/nokosahen/arm/command" for t, _ in self.node.published))

    def test_api_state_v2_and_v1(self):
        self.start_arm()
        feed(self.node, STATE)
        code, d = self.call("GET", "/api/arm/state", ck=self.guest)
        self.assertEqual(code, 200)
        self.assertNotIn("right", d)  # v1: 右は未対応
        feed(self.node, STATE_V2)
        code, d = self.call("GET", "/api/arm/state", ck=self.guest)
        self.assertEqual((d["left"]["speed"], d["right"]["speed"], d["run"]), (15, 40, "NONE"))
        self.assertTrue(d["configured"])

    def test_v2_commands_publish_normalized_json(self):
        self.start_arm()
        cases = [({"cmd": "start", "target": "l"}, {"cmd": "start", "target": "L"}),
                 ({"cmd": "start", "target": "r"}, {"cmd": "start", "target": "R"}),
                 ({"cmd": "start", "target": "alt"}, {"cmd": "start", "target": "ALT"}),
                 ({"cmd": "stop", "target": "all"}, {"cmd": "stop", "target": "ALL"}),
                 ({"cmd": "stop", "target": "R"}, {"cmd": "stop", "target": "R"}),
                 ({"cmd": "speed", "target": "R", "pwm": 40}, {"cmd": "speed", "target": "R", "pwm": 40}),
                 ({"cmd": "jog", "target": "l", "dir": "+"}, {"cmd": "jog", "target": "L", "dir": "+"}),
                 ({"cmd": "dirinv", "target": "r", "value": True}, {"cmd": "dirinv", "target": "R", "value": True}),
                 ({"cmd": "altpause", "ms": 300}, {"cmd": "altpause", "ms": 300}),
                 ({"cmd": "save"}, {"cmd": "save"}), ({"cmd": "load"}, {"cmd": "load"}), ({"cmd": "defaults"}, {"cmd": "defaults"})]
        for i, (body, want) in enumerate(cases, 1):
            self.assertEqual(self.call("POST", "/api/arm/command", body, self.admin)[0], 200, body)
            self.assertEqual(len(self.node.published), i, body)
            self.assertEqual(self.sent()[-1], want)

    def test_v2_invalid_is_400(self):
        self.start_arm()
        bad = [{"cmd": "start", "target": "ALL"}, {"cmd": "stop", "target": "ALT"}, {"cmd": "stop", "target": "X"}, {"cmd": "speed", "target": "ALL", "pwm": 1},
               {"cmd": "jog", "target": "ALT", "dir": "+"}, {"cmd": "dirinv", "target": "L"}, {"cmd": "dirinv", "target": "L", "value": 1},
               {"cmd": "dirinv", "value": True}, {"cmd": "altpause", "ms": 5001}, {"cmd": "altpause", "ms": -1}, {"cmd": "altpause", "ms": 1.5},
               {"cmd": "altpause", "ms": "5"}, {"cmd": "altpause"}, {"cmd": "start", "target": 1}, {"cmd": "stop", "target": ["L"]}]
        for body in bad:
            code, d = self.call("POST", "/api/arm/command", body, self.admin)
            self.assertEqual((code, d["error"]), (400, "bad_request"), body)
        self.assertEqual(self.node.published, [])

    def test_stop_all_has_priority_for_operator_and_in_estop(self):
        self.start_arm()
        self.teleop.soft_estop_engaged = True
        for body in ({"cmd": "stop", "target": "ALL"}, {"cmd": "stop", "target": "L"}, {"cmd": "stop", "target": "r"}, {"cmd": "stop"}):
            for ck in (self.op, self.admin):
                self.assertEqual(self.call("POST", "/api/arm/command", body, ck)[0], 200, body)
        self.assertEqual(len(self.node.published), 8)
        self.assertEqual([c.get("target") for c in self.sent()[:6]], ["ALL", "ALL", "L", "L", "R", "R"])

    def test_guest_forbidden_for_all_v2(self):
        self.start_arm()
        for body in ({"cmd": "stop", "target": "ALL"}, {"cmd": "start", "target": "ALT"}, {"cmd": "save"}, {"cmd": "dirinv", "target": "L", "value": True}):
            code, d = self.call("POST", "/api/arm/command", body, self.guest)
            self.assertEqual((code, d["error"]), (403, "guest_read_only"), body)
        self.assertEqual(self.node.published, [])

    def test_operator_v2_needs_grant_except_stop(self):
        self.start_arm()
        for body in ({"cmd": "start", "target": "ALT"}, {"cmd": "start", "target": "R"}, {"cmd": "save"}, {"cmd": "load"}, {"cmd": "defaults"},
                     {"cmd": "altpause", "ms": 1}, {"cmd": "dirinv", "target": "R", "value": False}, {"cmd": "speed", "target": "R", "pwm": 3},
                     {"cmd": "jog", "target": "R", "dir": "+"}):
            code, d = self.call("POST", "/api/arm/command", body, self.op)
            self.assertEqual((code, d["error"], d["missing"]), (403, "forbidden_capability", ["arm.control"]), body)
        self.assertEqual(self.node.published, [])

    def test_operator_with_grant_v2_all_pass(self):
        self.start_arm(perms=["arm.control"])
        for body in ({"cmd": "start", "target": "ALT"}, {"cmd": "save"}, {"cmd": "load"}, {"cmd": "defaults"}, {"cmd": "altpause", "ms": 1},
                     {"cmd": "dirinv", "target": "R", "value": False}, {"cmd": "stop", "target": "ALL"}):
            self.assertEqual(self.call("POST", "/api/arm/command", body, self.op)[0], 200, body)
        self.assertEqual(len(self.node.published), 7)

    def test_estop_blocks_v2_non_stop(self):
        self.start_arm()
        self.teleop.soft_estop_engaged = True
        for body in ({"cmd": "start", "target": "ALT"}, {"cmd": "start", "target": "R"}, {"cmd": "save"}, {"cmd": "load"}, {"cmd": "defaults"},
                     {"cmd": "altpause", "ms": 1}, {"cmd": "dirinv", "target": "L", "value": True}, {"cmd": "speed", "target": "R", "pwm": 3},
                     {"cmd": "jog", "target": "L", "dir": "-"}):
            code, d = self.call("POST", "/api/arm/command", body, self.admin)
            self.assertEqual((code, d["error"]), (409, "estop_engaged"), body)
        self.assertEqual(self.node.published, [])

    def test_rapid_repeats_are_accepted_one_publish_each(self):
        self.start_arm()
        for _ in range(5):
            self.assertEqual(self.call("POST", "/api/arm/command", {"cmd": "jog", "dir": "+"}, self.admin)[0], 200)
        self.assertEqual(len(self.node.published), 5)
        for _ in range(3):  # 冪等: 同じ stop を何度送っても成功
            self.assertEqual(self.call("POST", "/api/arm/command", {"cmd": "stop"}, self.admin)[0], 200)

    def test_invalid_is_400_and_publishes_nothing(self):
        self.start_arm()
        bad = [{}, {"cmd": "nope"}, {"cmd": "goto", "deg": 361}, {"cmd": "goto"}, {"cmd": "goto", "deg": "45"},
               {"cmd": "jog", "dir": "x"}, {"cmd": "speed", "pwm": 256}, {"cmd": "speed", "pwm": 1.5}, {"cmd": "speed", "pwm": True},
               {"cmd": "mode", "mode": "x"}]
        for body in bad:
            code, d = self.call("POST", "/api/arm/command", body, self.admin)
            self.assertEqual(code, 400, body)
            self.assertEqual(d["error"], "bad_request")
        self.assertEqual(self.node.published, [])

    def test_guest_is_forbidden_even_for_stop(self):
        self.start_arm()
        for body in ({"cmd": "stop"}, {"cmd": "start"}):
            code, d = self.call("POST", "/api/arm/command", body, self.guest)
            self.assertEqual((code, d["error"]), (403, "guest_read_only"))
        self.assertEqual(self.call("POST", "/api/arm/command", {"cmd": "stop"})[0], 401)
        self.assertEqual(self.node.published, [])

    def test_operator_needs_arm_control_but_stop_passes(self):
        self.start_arm()
        code, d = self.call("POST", "/api/arm/command", {"cmd": "stop"}, self.op)
        self.assertEqual(code, 200)
        self.assertEqual(self.sent(), [{"cmd": "stop"}])
        for body in ({"cmd": "start"}, {"cmd": "home"}, {"cmd": "goto", "deg": 10}, {"cmd": "jog", "dir": "+"},
                     {"cmd": "speed", "pwm": 1}, {"cmd": "mode", "mode": "bounce"}):
            code, d = self.call("POST", "/api/arm/command", body, self.op)
            self.assertEqual((code, d["error"]), (403, "forbidden_capability"), body)
            self.assertEqual(d["missing"], ["arm.control"])
            self.assertFalse(d["admin_only"])
        self.assertEqual(len(self.node.published), 1)

    def test_operator_with_grant_passes(self):
        self.start_arm(perms=["arm.control"])
        for body in ({"cmd": "start"}, {"cmd": "goto", "deg": 10}, {"cmd": "jog", "dir": "-"}):
            self.assertEqual(self.call("POST", "/api/arm/command", body, self.op)[0], 200, body)
        self.assertEqual(len(self.node.published), 3)

    def test_estop_blocks_everything_but_stop(self):
        self.start_arm()
        self.teleop.soft_estop_engaged = True
        for body in ({"cmd": "start"}, {"cmd": "home"}, {"cmd": "goto", "deg": 10}, {"cmd": "jog", "dir": "+"},
                     {"cmd": "speed", "pwm": 5}, {"cmd": "mode", "mode": "mech"}):
            code, d = self.call("POST", "/api/arm/command", body, self.admin)
            self.assertEqual((code, d["error"]), (409, "estop_engaged"), body)
        self.assertEqual(self.node.published, [])
        self.assertEqual(self.call("POST", "/api/arm/command", {"cmd": "stop"}, self.admin)[0], 200)
        self.assertEqual(self.call("POST", "/api/arm/command", {"cmd": "stop"}, self.op)[0], 200)
        self.assertEqual(self.sent(), [{"cmd": "stop"}, {"cmd": "stop"}])

    def test_not_available_without_arm(self):
        self.start_arm(with_arm=False)
        self.assertEqual(self.call("POST", "/api/arm/command", {"cmd": "stop"}, self.admin)[0], 404)
        self.assertEqual(self.call("GET", "/api/arm/state", ck=self.admin)[0], 404)


class RolesTest(unittest.TestCase):
    def test_tiers(self):
        self.assertEqual(roles.CAPABILITIES["arm.control"].tier, roles.TIER_GRANTABLE)
        self.assertEqual(roles.CAPABILITIES["arm.stop"].tier, roles.TIER_SAFE)
        self.assertIn("arm.stop", roles.role_caps(roles.ROLE_OPERATOR))
        self.assertIn("arm.stop", roles.role_caps(roles.ROLE_RESTRICTED))
        self.assertNotIn("arm.stop", roles.role_caps(roles.ROLE_VIEWER))
        self.assertNotIn("arm.control", roles.role_caps(roles.ROLE_OPERATOR))
        self.assertNotIn("arm.control", roles.role_caps(roles.ROLE_RESTRICTED))
        self.assertIn("arm.control", roles.role_caps(roles.ROLE_OPERATOR, ["arm.control"]))
        self.assertIn("arm.control", roles.role_caps(roles.ROLE_ADMIN))

    def test_rule(self):
        self.assertEqual(roles.required_capabilities("POST", "/api/arm/command", {"cmd": "stop"}), ["arm.stop"])
        for c in ("start", "home", "goto", "jog", "speed", "mode", "x", None):
            self.assertEqual(roles.required_capabilities("POST", "/api/arm/command", {"cmd": c}), ["arm.control"])
        self.assertEqual(roles.required_capabilities("POST", "/api/arm/command", {}), ["arm.control"])
        for t in ("L", "R", "ALL", None):
            self.assertEqual(roles.required_capabilities("POST", "/api/arm/command", {"cmd": "stop", "target": t}), ["arm.stop"])
        for body in ({"cmd": "start", "target": "ALT"}, {"cmd": "save"}, {"cmd": "load"}, {"cmd": "defaults"}, {"cmd": "altpause", "ms": 1},
                     {"cmd": "dirinv", "target": "L", "value": True}, {"cmd": "speed", "target": "R", "pwm": 1}):
            self.assertEqual(roles.required_capabilities("POST", "/api/arm/command", body), ["arm.control"])

    def test_static_caps_cover_new_samples(self):
        caps = roles._rule_static_caps(roles.API_RULES[("POST", "/api/arm/command")])
        self.assertEqual(set(caps), {"arm.stop", "arm.control"})
        roles.validate_tables()

    def test_labels_are_japanese(self):
        for n in ("arm.control", "arm.stop"):
            self.assertRegex(roles.CAPABILITIES[n].label, r"[ぁ-ん]")


PAGES = L.pages()
PC = PAGES["HTML"]
PC_MARKUP, PC_JS, PC_SCRIPTS = L.split(PC)

SIDE_IDS = ["armCol", "armState", "armDir", "armHomeSw", "armFarSw", "armPwmNow", "armBounces", "armErr", "armPwm", "armSpeedBtn", "armDirInv",
            "armJogMinusBtn", "armJogPlusBtn", "armStartBtn", "armStopBtn", "armCtl"]
IDS = (["armCard", "armBadge", "armConn", "armMode", "armRun", "armAltCycles", "armErr", "armLastResp", "armStopBtn", "armAltBtn", "armAltPause",
        "armAltPauseBtn", "armSaveBtn", "armLoadBtn", "armDefaultsBtn", "armHomeBtn", "armModeBounceBtn", "armModeMechBtn", "armAngle", "armDeg",
        "armGotoBtn", "armHint", "armSideHintR", "armCtl"]
       + [i + s for i in SIDE_IDS for s in "LR"])


class PageTest(unittest.TestCase):
    def test_card_and_buttons_exist_once(self):
        for i in IDS:
            self.assertEqual(len(re.findall(r'id="%s"' % i, PC_MARKUP)), 1, i)

    def test_card_is_in_settings_tab(self):
        a = PC_MARKUP.index('id="tab-settings"')
        self.assertGreater(PC_MARKUP.index('id="armCard"'), a)
        self.assertIn('href="#grpArm"', PC_MARKUP)

    def test_capability_marks(self):
        self.assertRegex(PC_MARKUP, r'data-cap="arm\.stop"[^>]*>\s*<button id="armStopBtn"')
        ctl = PC_MARKUP[PC_MARKUP.index('id="armCtl"'):PC_MARKUP.index('id="armHint"')]
        self.assertIn('data-cap="arm.control"', PC_MARKUP[PC_MARKUP.index('id="armCtl"') - 40:PC_MARKUP.index('id="armCtl"') + 20])
        for i in ("armAltBtn", "armAltPause", "armAltPauseBtn", "armSaveBtn", "armLoadBtn", "armDefaultsBtn", "armHomeBtn", "armGotoBtn", "armDeg"):
            self.assertIn('id="%s"' % i, ctl)
        self.assertNotIn("armStopBtn", ctl)  # 止めるは arm.control の外(権限が別)
        for s in "LR":
            self.assertRegex(PC_MARKUP, r'data-cap="arm\.stop"[^>]*>\s*<button id="armStopBtn%s"' % s)
            self.assertIn('data-cap="arm.control" id="armCtl%s"' % s, PC_MARKUP)
            ctls = PC_MARKUP[PC_MARKUP.index('id="armCtl%s"' % s):PC_MARKUP.index('id="armStopBtn%s"' % s)]
            for i in ("armPwm", "armSpeedBtn", "armDirInv", "armJogMinusBtn", "armJogPlusBtn", "armStartBtn"):
                self.assertIn('id="%s%s"' % (i, s), ctls)
        self.assertIn("左の原点出し・角度(エンコーダー)", PC_MARKUP)
        self.assertIn("<details", ctl)

    def test_js_behaviour_markers(self):
        for needle in ("/api/arm/state", "/api/arm/command", "JOG_MS = 150", "pointercancel", "visibilitychange", '"offline"',
                       "pagehide", "腕が動きます。周囲に人や物がありませんか?", "取得できません", "NKField.poll(fetchArm, 1000)",
                       'cmd: "stop"', 'cmd: "jog"'):
            self.assertIn(needle, PC_JS, needle)
        for needle in ("左右の腕が動きます。周囲に人や物がありませんか?", "いまの速度・向き反転・一時停止を、Unoに保存します", "Unoのファームが古い(右に未対応)",
                       'stopCmd("ALL"', 'cmd: "dirinv"', 'cmd: "altpause"', 'cmd: "save"', 'cmd: "load"', 'cmd: "defaults"', 'target: "ALT"',
                       "NKField.guard([els.deg, sides.L.pwm, sides.R.pwm, sides.L.inv, sides.R.inv, els.altPause])", "全部止めました"):
            self.assertIn(needle, PC_JS, needle)
        # 確認ダイアログ: 往復(CONFIRM_MSG)・交互(ALT_MSG)・保存(SAVE_MSG)・原点出し・角度だけ。stop・jog・speed・dirinv・mode・altpause・load・defaults は確認なし
        self.assertEqual(len(re.findall(r', CONFIRM_MSG', PC_JS)), 3)  # 左右の往復(共通のループで1回)+ 原点出し + 角度
        self.assertEqual(len(re.findall(r', ALT_MSG, newReason', PC_JS)), 1)
        self.assertEqual(len(re.findall(r', SAVE_MSG, newReason', PC_JS)), 1)
        for c in ("load", "defaults"):
            self.assertRegex(PC_JS, r'act\(\{ cmd: "%s" \}, "[^"]*", null, newReason\)' % c)
        self.assertNotRegex(PC_JS, r'cmd: "(?:jog|stop)"[^\n]*(?:CONFIRM_MSG|ALT_MSG|SAVE_MSG)')
        self.assertIn('{ cmd: "dirinv", target: k, value: want }, name + "の向き反転を" + (want ? "入れました" : "切りました"), null', PC_JS)
        self.assertIn('{ cmd: "speed", target: k, pwm: v }, name + "の速度を " + v + " にしました", null', PC_JS)
        # 止める系は、状態にかかわらず押せる(無効化の一覧に入れない)。無効になるのは閲覧専用・役割ロックだけ
        apply_calls = " ".join(re.findall(r"apply\(\[[^\]]*\]", PC_JS))
        for name in ("els.stopAll", "sides.L.stop", "sides.R.stop"):
            self.assertNotIn(name, apply_calls, name)
        self.assertIn("[els.stopAll, sides.L.stop, sides.R.stop].forEach", PC_JS)
        # ジョグは対象ごと
        self.assertIn('[sides.R.jogM, "R", "-"]', PC_JS)
        self.assertIn('cmd: "jog", target:', PC_JS)

    def test_layout_two_columns_responsive(self):
        self.assertIn('LR: "左右それぞれ往復中"', PC_JS)  # run="LR"(左右を別々にSTART)。未知の値は String(s.run) のまま表示
        self.assertIn("grid-template-columns:1fr 1fr", PC)
        self.assertRegex(PC, r"@media \(max-width:720px\)\{\.arm-cols\{grid-template-columns:1fr;\}\}")

    def test_js_has_no_emoji_or_exclamation_in_card(self):
        card = PC_MARKUP[PC_MARKUP.index('id="grpArm"'):PC_MARKUP.index('id="grpRules"')]
        self.assertNotRegex(card, "[!!\U0001F300-\U0001FAFF☀-➿]")
        self.assertNotRegex(card, r"font-weight:\s*[7-9]00|font-weight:\s*bold")

    @unittest.skipIf(NODE is None, "node not installed")
    def test_scripts_pass_node_check(self):
        for i, body in enumerate(PC_SCRIPTS):
            with tempfile.NamedTemporaryFile("w", suffix=".js", delete=False, encoding="utf-8") as f:
                f.write(body)
            r = subprocess.run([NODE, "--check", f.name], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, f"script#{i}: {r.stderr}")


if __name__ == "__main__":
    unittest.main()
