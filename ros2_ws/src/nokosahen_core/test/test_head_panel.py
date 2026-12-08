"""管理画面(PC版)の「頭(首)」カードのテスト(2026-12-01追加。test_arm_panel.py の流儀)。

- HeadController: コマンドの検証(greet / stop / move。手動の秒数は最大5.0秒)、発行されるJSON、状態(未受信/古い/正常)
- 実サーバー(make_dashboard_handler)でのAPI: GET /api/head/state、POST /api/head/command
  権限(guest 403、operatorは head.control が無いと403・stopは通る、付与後は通る、adminは通る)、緊急停止中は stop 以外 409
- 画面: HTMLにカードと各ボタンのidがある、ユーザー向けの文言に「ラズパイ」が無い、スクリプトが node --check を通る

実行: python -m pytest ros2_ws/src/nokosahen_core/test/test_head_panel.py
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

import test_account_roles_http as T  # noqa: E402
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


STATE = {"stamp": 1.0, "connected": True, "a_state": "STOP", "a_pwm": 20, "a_rem": 0.0,
         "b_state": "FWD", "b_pwm": 35, "b_rem": 1.5, "greet_running": False, "last_event": "GEND done", "last_reject": ""}


def feed(node, state):
    cb, _ = node.subs[dc.HeadController.STATE_TOPIC]
    cb(types.SimpleNamespace(data=json.dumps(state)))


class ValidateTest(unittest.TestCase):
    v = staticmethod(dc.HeadController.validate)

    def ok(self, data, expect):
        self.assertEqual(self.v(data), (expect, ""))

    def bad(self, data):
        cmd, why = self.v(data)
        self.assertIsNone(cmd, data)
        self.assertTrue(why)

    def test_greet_and_stop(self):
        self.ok({"cmd": "greet"}, {"cmd": "greet"})
        self.ok({"cmd": "greet", "junk": 1}, {"cmd": "greet"})
        self.ok({"cmd": "bow"}, {"cmd": "bow"})
        self.ok({"cmd": "look", "junk": 1}, {"cmd": "look"})
        self.ok({"cmd": "stop"}, {"cmd": "stop"})
        self.ok({"cmd": "stop", "motor": "a"}, {"cmd": "stop", "motor": "A"})
        self.bad({"cmd": "stop", "motor": "C"})

    def test_move(self):
        self.ok({"cmd": "move", "motor": "b", "dir": "f", "sec": 1}, {"cmd": "move", "motor": "B", "dir": "F", "sec": 1.0})
        self.ok({"cmd": "move", "motor": "A", "dir": "R", "sec": 1.04}, {"cmd": "move", "motor": "A", "dir": "R", "sec": 1.0})
        self.ok({"cmd": "move", "motor": "A", "dir": "R", "sec": 5}, {"cmd": "move", "motor": "A", "dir": "R", "sec": 5.0})
        self.ok({"cmd": "move", "motor": "A", "dir": "R", "sec": 0.1}, {"cmd": "move", "motor": "A", "dir": "R", "sec": 0.1})

    def test_manual_seconds_capped_at_5(self):
        self.assertEqual(dc.HeadController.MANUAL_MAX_SEC, 5.0)
        for sec in (5.1, 6, 29.9, 30, 31, 1e9):
            self.bad({"cmd": "move", "motor": "A", "dir": "F", "sec": sec})

    def test_move_invalid(self):
        for sec in (0, 0.04, -1, "1", None, True, float("nan"), float("inf"), [1]):
            self.bad({"cmd": "move", "motor": "A", "dir": "F", "sec": sec})
        self.bad({"cmd": "move", "motor": "A", "dir": "F"})
        self.bad({"cmd": "move", "motor": "C", "dir": "F", "sec": 1})
        self.bad({"cmd": "move", "dir": "F", "sec": 1})
        for d in ("X", "", None, 1, "+"):
            self.bad({"cmd": "move", "motor": "A", "dir": d, "sec": 1})

    def test_speed_and_reset(self):
        self.ok({"cmd": "speed", "motor": "a", "pwm": 60}, {"cmd": "speed", "motor": "A", "pwm": 60, "via": "dashboard"})
        self.ok({"cmd": "speed", "motor": "B", "pwm": 100}, {"cmd": "speed", "motor": "B", "pwm": 100, "via": "dashboard"})
        self.ok({"cmd": "speed", "motor": "B", "pwm": 1}, {"cmd": "speed", "motor": "B", "pwm": 1, "via": "dashboard"})
        self.ok({"cmd": "speed_reset", "junk": 1}, {"cmd": "speed_reset"})
        # 上限は引数(ノードの test_pwm_max)
        self.assertEqual(self.v({"cmd": "speed", "motor": "A", "pwm": 150}, 200)[1], "")
        self.assertIsNone(self.v({"cmd": "speed", "motor": "A", "pwm": 201}, 200)[0])

    def test_speed_with_dir(self):
        self.ok({"cmd": "speed", "motor": "A", "dir": "F", "pwm": 60}, {"cmd": "speed", "motor": "A", "pwm": 60, "via": "dashboard", "dir": "F"})
        self.ok({"cmd": "speed", "motor": "a", "dir": " r ", "pwm": 30}, {"cmd": "speed", "motor": "A", "pwm": 30, "via": "dashboard", "dir": "R"})
        for bad in ({"cmd": "speed", "motor": "B", "dir": "F", "pwm": 30}, {"cmd": "speed", "motor": "A", "dir": "X", "pwm": 30},
                    {"cmd": "speed", "motor": "A", "dir": 1, "pwm": 30}, {"cmd": "speed", "motor": "A", "dir": "F", "pwm": 101}):
            self.bad(bad)

    def test_move_with_one_shot_pwm(self):
        mv = {"cmd": "move", "motor": "A", "dir": "R", "sec": 1.0}
        self.ok(dict(mv, pwm=40), dict(mv, pwm=40, via="dashboard"))
        self.ok(dict(mv, pwm=100), dict(mv, pwm=100, via="dashboard"))
        self.ok(mv, mv)                                   # pwm なしは従来どおり(via も付かない)
        self.ok(dict(mv, pwm=None), mv)
        for bad in (0, -1, 101, 255, 1.5, "40", True):
            self.bad(dict(mv, pwm=bad))
        self.assertEqual(self.v(dict(mv, pwm=150), 200)[1], "")

    def test_speed_invalid(self):
        for pwm in (0, -1, 101, 255, 256, 20.5, "20", None, True, [20], float("nan")):
            self.bad({"cmd": "speed", "motor": "A", "pwm": pwm})
        self.bad({"cmd": "speed", "motor": "A"})
        self.bad({"cmd": "speed", "pwm": 20})
        self.bad({"cmd": "speed", "motor": "C", "pwm": 20})

    def test_unknown_or_malformed(self):
        for d in (None, [], "greet", {}, {"cmd": "GREET"}, {"cmd": "reboot"}, {"cmd": None}, {"cmd": ["greet"]}, {"cmd": 1},
                  {"cmd": "poll"}, {"cmd": "raw", "line": "A F"}):
            self.bad(d)


class ControllerTest(unittest.TestCase):
    def make(self):
        self.node, self.clock = FakeNode(), Clock()
        self.head = dc.HeadController(self.node, clock=self.clock)

    def test_topics_and_qos(self):
        self.make()
        self.assertEqual(dc.HeadController.COMMAND_TOPIC, "/nokosahen/head/command")
        self.assertEqual(dc.HeadController.STATE_TOPIC, "/nokosahen/head/state")
        self.assertIn(dc.HeadController.COMMAND_TOPIC, self.node.pubs)
        qos = self.node.subs[dc.HeadController.STATE_TOPIC][1]
        if not isinstance(qos, int):
            self.assertEqual(qos.depth, 1)
            self.assertEqual(qos.durability.name, "TRANSIENT_LOCAL")

    def test_send_publishes_json(self):
        self.make()
        self.head.send({"cmd": "greet"})
        self.assertEqual(len(self.node.published), 1)
        topic, data = self.node.published[0]
        self.assertEqual(topic, "/nokosahen/head/command")
        self.assertEqual(json.loads(data), {"cmd": "greet"})

    def test_status_never_received_fresh_and_stale(self):
        self.make()
        s = self.head.status()
        self.assertTrue(s["stale"])
        self.assertFalse(s["configured"])
        self.assertIsNone(s["age_s"])
        feed(self.node, STATE)
        s = self.head.status()
        self.assertFalse(s["stale"])
        self.assertTrue(s["configured"])
        self.assertEqual((s["a_state"], s["b_state"], s["b_rem"]), ("STOP", "FWD", 1.5))
        self.assertEqual(s["manual_max_sec"], 5.0)
        self.clock.t += 3.5
        s = self.head.status()
        self.assertTrue(s["stale"])
        self.assertFalse(s["configured"])

    def test_disconnected_is_not_configured(self):
        self.make()
        feed(self.node, dict(STATE, connected=False))
        s = self.head.status()
        self.assertFalse(s["stale"])
        self.assertFalse(s["configured"])

    def test_garbage_state_ignored(self):
        self.make()
        cb, _ = self.node.subs[dc.HeadController.STATE_TOPIC]
        for raw in ("not json", "[1,2]", "null", ""):
            cb(types.SimpleNamespace(data=raw))
        self.assertTrue(self.head.status()["stale"])


class ApiBase(T.Base):
    def start_head(self, perms=None, with_head=True):
        T.Bridge.posts = []
        T.Pi.posts = []
        self.teleop = T.FakeTeleop()
        self.store = self.make_store(True, perms)
        self.node, self.clock = FakeNode(), Clock()
        self.head = dc.HeadController(self.node, clock=self.clock) if with_head else None
        handler = dc.make_dashboard_handler(
            lambda: b"<html></html>", lambda: {}, self.teleop, head=self.head,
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


MOVE = {"cmd": "move", "motor": "B", "dir": "F", "sec": 1.0}


class ApiTest(ApiBase):
    def test_state_requires_login_and_guest_can_read(self):
        self.start_head()
        self.assertEqual(self.call("GET", "/api/head/state")[0], 401)
        for ck in (self.guest, self.op, self.admin):
            code, d = self.call("GET", "/api/head/state", ck=ck)
            self.assertEqual(code, 200)
            self.assertTrue(d["stale"])
            self.assertFalse(d["configured"])

    def test_state_fresh_and_stale(self):
        self.start_head()
        feed(self.node, STATE)
        code, d = self.call("GET", "/api/head/state", ck=self.guest)
        self.assertEqual(code, 200)
        self.assertTrue(d["configured"])
        self.assertEqual((d["a_state"], d["b_state"]), ("STOP", "FWD"))
        self.clock.t += 10
        self.assertTrue(self.call("GET", "/api/head/state", ck=self.guest)[1]["stale"])

    def test_admin_commands_publish_exactly_once(self):
        self.start_head()
        cases = [{"cmd": "greet"}, {"cmd": "stop"}, dict(MOVE), {"cmd": "move", "motor": "a", "dir": "r", "sec": 2.04}]
        want = [{"cmd": "greet"}, {"cmd": "stop"}, dict(MOVE), {"cmd": "move", "motor": "A", "dir": "R", "sec": 2.0}]
        for i, body in enumerate(cases, 1):
            self.assertEqual(self.call("POST", "/api/head/command", body, self.admin), (200, {"ok": True}), body)
            self.assertEqual(len(self.node.published), i, body)
        self.assertEqual(self.sent(), want)
        self.assertTrue(all(t == "/nokosahen/head/command" for t, _ in self.node.published))

    def test_invalid_is_400_and_publishes_nothing(self):
        self.start_head()
        bad = [{}, {"cmd": "nope"}, {"cmd": "move"}, dict(MOVE, sec=5.1), dict(MOVE, sec=30), dict(MOVE, sec=0), dict(MOVE, sec="1"),
               dict(MOVE, motor="C"), dict(MOVE, dir="X"), {"cmd": "stop", "motor": "Z"}]
        for body in bad:
            code, d = self.call("POST", "/api/head/command", body, self.admin)
            self.assertEqual((code, d["error"]), (400, "bad_request"), body)
        self.assertEqual(self.node.published, [])

    def test_guest_is_forbidden_even_for_stop(self):
        self.start_head()
        for body in ({"cmd": "stop"}, {"cmd": "greet"}, dict(MOVE)):
            code, d = self.call("POST", "/api/head/command", body, self.guest)
            self.assertEqual((code, d["error"]), (403, "guest_read_only"), body)
        self.assertEqual(self.call("POST", "/api/head/command", {"cmd": "stop"})[0], 401)
        self.assertEqual(self.node.published, [])

    def test_operator_needs_head_control_but_stop_passes(self):
        self.start_head()
        self.assertEqual(self.call("POST", "/api/head/command", {"cmd": "stop"}, self.op)[0], 200)
        self.assertEqual(self.sent(), [{"cmd": "stop"}])
        for body in ({"cmd": "greet"}, dict(MOVE)):
            code, d = self.call("POST", "/api/head/command", body, self.op)
            self.assertEqual((code, d["error"], d["missing"]), (403, "forbidden_capability", ["head.control"]), body)
            self.assertFalse(d["admin_only"])
        self.assertEqual(len(self.node.published), 1)

    def test_operator_with_grant_passes(self):
        self.start_head(perms=["head.control"])
        for body in ({"cmd": "greet"}, dict(MOVE), {"cmd": "stop"}):
            self.assertEqual(self.call("POST", "/api/head/command", body, self.op)[0], 200, body)
        self.assertEqual(len(self.node.published), 3)

    def test_estop_blocks_everything_but_stop(self):
        self.start_head()
        self.teleop.soft_estop_engaged = True
        for body in ({"cmd": "greet"}, dict(MOVE)):
            code, d = self.call("POST", "/api/head/command", body, self.admin)
            self.assertEqual((code, d["error"]), (409, "estop_engaged"), body)
        self.assertEqual(self.node.published, [])
        for ck in (self.admin, self.op):
            self.assertEqual(self.call("POST", "/api/head/command", {"cmd": "stop"}, ck)[0], 200)
        self.assertEqual(self.sent(), [{"cmd": "stop"}, {"cmd": "stop"}])

    def test_not_available_without_head(self):
        self.start_head(with_head=False)
        self.assertEqual(self.call("POST", "/api/head/command", {"cmd": "stop"}, self.admin)[0], 404)
        self.assertEqual(self.call("GET", "/api/head/state", ck=self.admin)[0], 404)


IDLE = dict(STATE, b_state="STOP", b_rem=0.0, test_pwm_max=100)
SPEED_A = {"cmd": "speed", "motor": "A", "pwm": 60}


class SpeedApiTest(ApiBase):
    def idle(self, **kw):
        self.start_head(**kw)
        feed(self.node, IDLE)

    def test_admin_speed_and_reset_publish_once(self):
        self.idle()
        self.assertEqual(self.call("POST", "/api/head/command", SPEED_A, self.admin), (200, {"ok": True}))
        self.assertEqual(self.call("POST", "/api/head/command", {"cmd": "speed_reset"}, self.admin), (200, {"ok": True}))
        self.assertEqual(self.sent(), [{"cmd": "speed", "motor": "A", "pwm": 60, "via": "dashboard"}, {"cmd": "speed_reset"}])

    def test_move_with_pwm_rules(self):
        mv = {"cmd": "move", "motor": "A", "dir": "R", "sec": 1.0}
        self.idle()
        self.assertEqual(self.call("POST", "/api/head/command", dict(mv, pwm=40), self.admin), (200, {"ok": True}))
        self.assertEqual(self.sent(), [dict(mv, pwm=40, via="dashboard")])
        for pwm in (0, 101):
            code, d = self.call("POST", "/api/head/command", dict(mv, pwm=pwm), self.admin)
            self.assertEqual((code, d["error"]), (400, "bad_request"), pwm)
        feed(self.node, dict(IDLE, a_state="REV"))   # 動作中は、pwm つきだけ拒否(従来の move は、そのまま)
        code, d = self.call("POST", "/api/head/command", dict(mv, pwm=40), self.admin)
        self.assertEqual((code, d["error"]), (409, "head_busy"))
        self.assertEqual(self.call("POST", "/api/head/command", mv, self.admin)[0], 200)

    def test_directional_speed_is_published_with_dir(self):
        self.idle()
        for d in ("F", "R"):
            self.assertEqual(self.call("POST", "/api/head/command", dict(SPEED_A, dir=d), self.admin), (200, {"ok": True}))
        code, d = self.call("POST", "/api/head/command", {"cmd": "speed", "motor": "B", "dir": "F", "pwm": 30}, self.admin)
        self.assertEqual((code, d["error"]), (400, "bad_request"))
        self.assertEqual(self.sent(), [dict(SPEED_A, via="dashboard", dir="F"), dict(SPEED_A, via="dashboard", dir="R")])

    def test_upper_limit_comes_from_node_state(self):
        self.idle()
        for pwm in (101, 255):
            code, d = self.call("POST", "/api/head/command", dict(SPEED_A, pwm=pwm), self.admin)
            self.assertEqual((code, d["error"]), (400, "bad_request"), pwm)
            self.assertIn("100", d["message"])
        self.assertEqual(self.node.published, [])
        feed(self.node, dict(IDLE, test_pwm_max=150))   # ノードのパラメータを上げると、サーバーも従う
        self.assertEqual(self.call("POST", "/api/head/command", dict(SPEED_A, pwm=150), self.admin)[0], 200)
        self.assertEqual(self.call("POST", "/api/head/command", dict(SPEED_A, pwm=151), self.admin)[0], 400)

    def test_default_limit_without_state_is_100_but_stale_is_409(self):
        self.start_head()
        self.assertEqual(self.head.test_pwm_max(), 100)
        self.assertEqual(self.call("POST", "/api/head/command", dict(SPEED_A, pwm=101), self.admin)[0], 400)
        self.assertEqual(self.call("POST", "/api/head/command", SPEED_A, self.admin)[1]["error"], "head_busy")   # 状態が届いていない
        self.assertEqual(self.node.published, [])

    def test_zero_and_junk_are_400(self):
        self.idle()
        for body in (dict(SPEED_A, pwm=0), dict(SPEED_A, pwm=-5), dict(SPEED_A, pwm="60"), dict(SPEED_A, pwm=True), dict(SPEED_A, motor="C"),
                     {"cmd": "speed", "motor": "A"}):
            code, d = self.call("POST", "/api/head/command", body, self.admin)
            self.assertEqual((code, d["error"]), (400, "bad_request"), body)
        self.assertEqual(self.node.published, [])

    def test_rejected_while_moving_or_greeting(self):
        self.idle()
        for st in (dict(IDLE, a_state="REV"), dict(IDLE, b_state="FWD"), dict(IDLE, greet_running=True),
                   dict(IDLE, sequence="bow"), dict(IDLE, connected=False)):
            feed(self.node, st)
            for body in (SPEED_A, {"cmd": "speed_reset"}):
                code, d = self.call("POST", "/api/head/command", body, self.admin)
                self.assertEqual((code, d["error"]), (409, "head_busy"), (st, body))
        self.assertEqual(self.node.published, [])
        feed(self.node, dict(IDLE, a_state="REV"))
        self.assertIn("動いている間は、変えられません", self.call("POST", "/api/head/command", SPEED_A, self.admin)[1]["message"])

    def test_estop_rejects_speed_and_reset(self):
        self.idle()
        self.teleop.soft_estop_engaged = True
        for body in (SPEED_A, {"cmd": "speed_reset"}):
            code, d = self.call("POST", "/api/head/command", body, self.admin)
            self.assertEqual((code, d["error"]), (409, "estop_engaged"), body)
        self.assertEqual(self.node.published, [])

    def test_permissions(self):
        self.idle()
        self.assertEqual(self.call("POST", "/api/head/command", SPEED_A)[0], 401)
        for body in (SPEED_A, {"cmd": "speed_reset"}):
            code, d = self.call("POST", "/api/head/command", body, self.guest)
            self.assertEqual((code, d["error"]), (403, "guest_read_only"), body)
            code, d = self.call("POST", "/api/head/command", body, self.op)   # operator は既定で head.control を持たない
            self.assertEqual((code, d["error"], d["missing"]), (403, "forbidden_capability", ["head.control"]), body)
        self.assertEqual(self.node.published, [])
        self.assertEqual(self.call("POST", "/api/head/command", SPEED_A, self.admin)[0], 200)

    def test_operator_with_grant_passes(self):
        self.idle(perms=["head.control"])
        self.assertEqual(self.call("POST", "/api/head/command", SPEED_A, self.op)[0], 200)
        self.assertEqual(self.call("POST", "/api/head/command", {"cmd": "speed_reset"}, self.op)[0], 200)

    def test_existing_commands_unchanged(self):
        self.idle()
        for body, want in (({"cmd": "greet"}, {"cmd": "greet"}), (dict(MOVE), dict(MOVE)), ({"cmd": "stop"}, {"cmd": "stop"})):
            self.node.published.clear()
            self.assertEqual(self.call("POST", "/api/head/command", body, self.admin), (200, {"ok": True}))
            self.assertEqual(self.sent(), [want])

    def test_status_carries_limit(self):
        self.idle()
        self.assertEqual(self.call("GET", "/api/head/state", ck=self.guest)[1]["test_pwm_max"], 100)


class RolesTest(unittest.TestCase):
    def test_tiers(self):
        self.assertEqual(roles.CAPABILITIES["head.control"].tier, roles.TIER_GRANTABLE)
        self.assertEqual(roles.CAPABILITIES["head.stop"].tier, roles.TIER_SAFE)
        self.assertIn("head.stop", roles.role_caps(roles.ROLE_OPERATOR))
        self.assertIn("head.stop", roles.role_caps(roles.ROLE_RESTRICTED))
        self.assertNotIn("head.stop", roles.role_caps(roles.ROLE_VIEWER))
        self.assertNotIn("head.control", roles.role_caps(roles.ROLE_OPERATOR))
        self.assertNotIn("head.control", roles.role_caps(roles.ROLE_RESTRICTED))
        self.assertIn("head.control", roles.role_caps(roles.ROLE_OPERATOR, ["head.control"]))
        self.assertIn("head.control", roles.role_caps(roles.ROLE_ADMIN))

    def test_rule(self):
        self.assertEqual(roles.required_capabilities("POST", "/api/head/command", {"cmd": "stop"}), ["head.stop"])
        self.assertEqual(roles.required_capabilities("POST", "/api/head/command", {"cmd": "stop", "motor": "A"}), ["head.stop"])
        for c in ("greet", "bow", "look", "move", "speed", "x", None):
            self.assertEqual(roles.required_capabilities("POST", "/api/head/command", {"cmd": c}), ["head.control"])
        self.assertEqual(roles.required_capabilities("POST", "/api/head/command", {}), ["head.control"])
        # 腕の規則は変わらない
        self.assertEqual(roles.required_capabilities("POST", "/api/arm/command", {"cmd": "stop"}), ["arm.stop"])
        self.assertEqual(roles.required_capabilities("POST", "/api/arm/command", {"cmd": "start"}), ["arm.control"])

    def test_static_caps_and_tables(self):
        caps = roles._rule_static_caps(roles.API_RULES[("POST", "/api/head/command")])
        self.assertEqual(set(caps), {"head.stop", "head.control"})
        roles.validate_tables()

    def test_labels_are_japanese(self):
        for n in ("head.control", "head.stop"):
            self.assertRegex(roles.CAPABILITIES[n].label, r"[ぁ-ん]")


PAGES = L.pages()
PC = PAGES["HTML"]
PC_MARKUP, PC_JS, PC_SCRIPTS = L.split(PC)

IDS = ["headCard", "headBadge", "headConn", "headGreet", "headAState", "headBState", "headEvent", "headAPwm", "headAPwmR", "headBPwm", "headPwmNote", "headHint", "headStopBtn", "headCtl",
       "headGreetBtn", "headLeftBtn", "headLeftSec", "headRightBtn", "headRightSec", "headBowBtn", "headBowSec", "headBackBtn", "headBackSec", "headLeftPwm", "headRightPwm", "headBowPwm", "headBackPwm",
       "headPwmBox", "headAFwdPwmIn", "headAFwdPwmSet", "headARevPwmIn", "headARevPwmSet", "headBPwmIn", "headBPwmSet", "headPwmResetBtn", "headPwmMaxText"]


class PageTest(unittest.TestCase):
    def test_card_and_buttons_exist_once(self):
        for i in IDS:
            self.assertEqual(len(re.findall(r'id="%s"' % i, PC_MARKUP)), 1, i)

    def test_card_is_in_settings_tab_and_toc(self):
        self.assertGreater(PC_MARKUP.index('id="headCard"'), PC_MARKUP.index('id="tab-settings"'))
        self.assertIn('href="#grpHead"', PC_MARKUP)
        self.assertIn('id="grpHead"', PC_MARKUP)

    def test_capability_marks(self):
        self.assertRegex(PC_MARKUP, r'data-cap="head\.stop"[^>]*>\s*<button id="headStopBtn"')
        ctl_at = PC_MARKUP.index('id="headCtl"')
        self.assertIn('data-cap="head.control"', PC_MARKUP[ctl_at - 40:ctl_at + 20])
        ctl = PC_MARKUP[ctl_at:PC_MARKUP.index('id="headHint"')]
        for i in IDS[IDS.index("headGreetBtn"):]:
            self.assertIn('id="%s"' % i, ctl)
        self.assertNotIn("headStopBtn", ctl)   # 止めるは head.control の外(権限が別)

    def test_seconds_inputs_default_and_max(self):
        for i in ("headLeftSec", "headRightSec", "headBowSec", "headBackSec"):
            tag = re.search(r'<input id="%s"[^>]*>' % i, PC_MARKUP).group(0)
            self.assertIn('value="1.0"', tag)
            self.assertIn('max="5"', tag)
            self.assertIn('min="0.1"', tag)

    def test_test_speed_controls(self):
        box = PC_MARKUP[PC_MARKUP.index('id="headPwmBox"'):PC_MARKUP.index('id="headHint"')]
        for i in ("headAFwdPwmIn", "headAFwdPwmSet", "headARevPwmIn", "headARevPwmSet", "headBPwmIn", "headBPwmSet", "headPwmResetBtn", "headPwmMaxText"):
            self.assertIn('id="%s"' % i, box)
        self.assertEqual(box.count('class="pwm-in"'), 3)   # 頭A はのけぞり・お辞儀の2つ、頭B は1つ
        self.assertNotIn("headAPwmIn", box)
        self.assertEqual(re.search(r'<input id="headAFwdPwmIn"[^>]*>', box).group(0).count('value="40"'), 1)
        self.assertEqual(re.search(r'<input id="headARevPwmIn"[^>]*>', box).group(0).count('value="20"'), 1)
        self.assertEqual(re.search(r'<input id="headBPwmIn"[^>]*>', box).group(0).count('value="35"'), 1)
        for i in ("headAFwdPwmIn", "headARevPwmIn", "headBPwmIn"):
            tag = re.search(r'<input id="%s"[^>]*>' % i, box).group(0)
            self.assertIn('min="1"', tag)
            self.assertIn('max="100"', tag)
        # 表示(目立つ警告色の文字と文字の状態)は、権限の枠(head.control)の外=閲覧者にも見える
        self.assertLess(PC_MARKUP.index('id="headPwmNote"'), PC_MARKUP.index('id="headCtl"'))
        self.assertIn("head-warn", PC_MARKUP)
        # 説明: あいさつには効かない・端に当たる衝撃・短い秒数から・自動で戻る
        for t in ("テスト用の速度", "設定する", "すべて既定に戻す", "のけぞり(後ろに倒れる向き)", "お辞儀(前に倒れる向き)", "ロボット本体が決めた速さ", "左右を見てお辞儀", "衝撃が強く", "0.5秒", "周囲を空けて",
                  "既定(のけぞり=40、お辞儀=20、左右=35)に戻ります", "動いている間は変えられません"):
            self.assertIn(t, box, t)
        # 入力欄は、共通ヘルパーに登録する(ポーリングで書き換えられない)
        self.assertIn("NKField.guard([els.aFwdIn, els.aRevIn, els.bIn])", PC_JS)

    def test_one_shot_pwm_inputs(self):
        for i in ("headLeftPwm", "headRightPwm", "headBowPwm", "headBackPwm"):
            tag = re.search(r'<input id="%s"[^>]*>' % i, PC_MARKUP).group(0)
            self.assertIn('min="1"', tag)
            self.assertIn('max="100"', tag)
            self.assertNotIn("value=", tag)   # 空欄 = 設定された速度
            self.assertIn('NKField.guard(MOVES.map((m) => m.pwm))', PC_JS)
        self.assertEqual(PC_MARKUP.count("この動きだけのPWM(任意)"), 4 + 1)   # 4つの行と、説明文
        self.assertIn("payload.pwm = pv", PC_JS)

    def test_test_speed_js_markers(self):
        for needle in ('cmd: "speed"', 'cmd: "speed_reset"', "test_pwm_active", "test_pwm_revert_in", "test_pwm_max", "テスト用の速度を使用中。あと ",
                       "で既定の速度に戻ります", "動いている間は、変えられません", "a_pwm_r"):
            self.assertIn(needle, PC_JS, needle)
        self.assertRegex(PC_JS, r'sendPwm\(els\.aFwdIn, "A", "のけぞり", "F"\)')
        self.assertRegex(PC_JS, r'sendPwm\(els\.aRevIn, "A", "お辞儀", "R"\)')
        self.assertRegex(PC_JS, r'sendPwm\(els\.bIn, "B"')

    def test_buttons_text(self):
        for t in ("左右を見てお辞儀", "お辞儀だけ", "左右を見回すだけ", "止める", "左を向く", "右を向く", "お辞儀", "のけぞる"):
            self.assertIn(t, PC_MARKUP)

    def test_js_behaviour_markers(self):
        for needle in ("/api/head/state", "/api/head/command", "NKField.poll(fetchHead, 1000)", 'cmd: "stop"', 'cmd: "greet"', 'cmd: "move"',
                       "頭が動きます。周囲に人や物がありませんか?", "取得できません", "MAX_SEC = 5.0", "あいさつ中です"):
            self.assertIn(needle, PC_JS, needle)
        # 動かす向き: 左=B正転(FT)、右=B逆転(RT)、お辞儀=A逆転(RT)、のけぞる=A正転(FT)
        self.assertRegex(PC_JS, r'headLeftBtn"\), sec: \$h\("headLeftSec"\), pwm: \$h\("headLeftPwm"\), motor: "B", dir: "F"')
        self.assertRegex(PC_JS, r'headRightBtn"\), sec: \$h\("headRightSec"\), pwm: \$h\("headRightPwm"\), motor: "B", dir: "R"')
        self.assertRegex(PC_JS, r'headBowBtn"\), sec: \$h\("headBowSec"\), pwm: \$h\("headBowPwm"\), motor: "A", dir: "R"')
        self.assertRegex(PC_JS, r'headBackBtn"\), sec: \$h\("headBackSec"\), pwm: \$h\("headBackPwm"\), motor: "A", dir: "F"')
        # 止めるは、確認なし・状態にかかわらず押せる(無効になるのは閲覧専用・役割ロックだけ)
        self.assertNotRegex(PC_JS, r'post\(\{ cmd: "stop" \}\)[^\n]*confirm')
        self.assertNotIn("apply([els.stop", PC_JS)

    def test_no_raspi_wording_for_users(self):
        card = PC_MARKUP[PC_MARKUP.index('id="grpHead"'):PC_MARKUP.index('id="grpRules"')]
        js = PC_JS[PC_JS.index("頭(首)カード"):PC_JS.index("__ACCOUNTS_JS__") if "__ACCOUNTS_JS__" in PC_JS else len(PC_JS)]
        for text in (card, js):
            for w in ("ラズパイ", "ラズベリー", "Raspberry", "raspi", "Raspi"):
                self.assertNotIn(w, text, w)

    def test_card_has_no_emoji_or_exclamation(self):
        card = PC_MARKUP[PC_MARKUP.index('id="grpHead"'):PC_MARKUP.index('id="grpRules"')]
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
