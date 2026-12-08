"""腕ふり(移動中)と呼びかけ時の頭の動きの、設定・判定・director接続・管理画面のテスト(2026-12-01追加)。

- 純粋関数: classify_motion(直進/旋回/停止、ヒステリシス)、MotionTracker(短い遅延・データ途絶で即停止)、ArmSwingPlanner(状態が変わったときだけ発行)
- 設定: 既定・保存・再起動をまたぐ保持・一部だけ変更・不正は拒否・壊れたファイルは既定
- behavior_director: head_action どおりのコマンドを呼びかけ1回につき1回だけ出す(none・緊急停止中・手動運転中・人がいないときは出さない)、
  腕ふりの tick(odom → 左右交互の開始/全部止める)。ROS・ロボットには触れない(スタブのpublisherに溜まるだけ)
- 管理画面: GET/POST /api/motion_actions の権限(guest 403、operatorは arm.control / head.control が無いと403、付与後は通る)、
  カード・ボタンのHTML、スクリプトが node --check を通る

実行: python -m unittest discover -s ros2_ws/src/nokosahen_core/test -p "test_motion_actions.py"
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
sys.path.insert(0, str(HERE.parent))

import test_account_roles_http as T  # noqa: E402
import test_behavior_rules as tb  # noqa: E402
import test_dashboard_layout as L  # noqa: E402
import test_head_panel as H  # noqa: E402  (FakeNode・Clock の共用。テストクラスは使わない)

from nokosahen_core import dashboard_common as dc  # noqa: E402
from nokosahen_core import motion_actions as ma  # noqa: E402
from nokosahen_core import roles  # noqa: E402

NODE = shutil.which("node")
bd = tb.bd


# ---------------------------------------------------------------- 判定(純粋関数)
class ClassifyTest(unittest.TestCase):
    def test_basic(self):
        c = ma.classify_motion
        self.assertEqual(c(0.3, 0.0), "straight")
        self.assertEqual(c(-0.3, 0.0), "straight")       # 後退も直進(前後の速度)
        self.assertEqual(c(0.3, 0.2), "straight")        # ゆるい曲がりは直進
        self.assertEqual(c(0.0, 0.8), "turn")             # その場の旋回
        self.assertEqual(c(0.02, -0.8), "turn")
        self.assertEqual(c(0.3, 1.0), "turn")             # 進みながらでも急なカーブは旋回
        self.assertEqual(c(0.0, 0.0), "stop")
        self.assertEqual(c(0.03, 0.05), "stop")

    def test_invalid_is_stop(self):
        for v in (None, "x", float("nan"), float("inf"), True, [1]):
            self.assertEqual(ma.classify_motion(v, 0.0), "stop")
            self.assertEqual(ma.classify_motion(0.3, v), "stop")

    def test_hysteresis_straight(self):
        c = ma.classify_motion
        mid = (ma.V_ON + ma.V_OFF) / 2          # 始まりの値と保つ値の間
        self.assertEqual(c(mid, 0.0, "stop"), "stop")
        self.assertEqual(c(mid, 0.0, "straight"), "straight")
        self.assertEqual(c(ma.V_OFF - 0.01, 0.0, "straight"), "stop")

    def test_hysteresis_turn(self):
        c = ma.classify_motion
        mid = (ma.W_ON + ma.W_OFF) / 2
        self.assertEqual(c(0.0, mid, "stop"), "stop")
        self.assertEqual(c(0.0, mid, "turn"), "turn")
        self.assertEqual(c(0.0, ma.W_OFF - 0.01, "turn"), "stop")

    def test_hysteresis_arc_boundary(self):
        c = ma.classify_motion
        w = ma.W_ARC * 1.1                        # 直進中ならまだ直進、止まった状態からなら旋回
        self.assertEqual(c(0.3, w, "straight"), "straight")
        self.assertEqual(c(0.3, w, "stop"), "turn")


class TrackerTest(unittest.TestCase):
    def run_seq(self, tr, samples, t0=0.0, dt=0.2):
        out = []
        for i, (v, w) in enumerate(samples):
            out.append(tr.update(t0 + i * dt, v, w))
        return out

    def test_straight_needs_short_delay(self):
        tr = ma.MotionTracker()
        out = self.run_seq(tr, [(0.3, 0.0)] * 6)
        self.assertEqual(out[0], "stop")
        self.assertEqual(out[-1], "straight")
        first = out.index("straight")
        self.assertGreaterEqual(first * 0.2, ma.CONFIRM_SEC - 1e-9)

    def test_brief_dropout_does_not_flicker(self):
        tr = ma.MotionTracker()
        self.run_seq(tr, [(0.3, 0.0)] * 6)
        self.assertEqual(tr.state, "straight")
        out = self.run_seq(tr, [(0.0, 0.0)] * 3 + [(0.3, 0.0)] * 3, t0=2.0)   # 0.6秒の一瞬の停止
        self.assertEqual(set(out), {"straight"})

    def test_stop_after_stop_confirm(self):
        tr = ma.MotionTracker()
        self.run_seq(tr, [(0.3, 0.0)] * 6)
        out = self.run_seq(tr, [(0.0, 0.0)] * 10, t0=2.0)
        self.assertEqual(out[-1], "stop")
        self.assertGreaterEqual(out.index("stop") * 0.2, ma.STOP_CONFIRM_SEC - 1e-9)

    def test_turn_in_place_then_straight(self):
        tr = ma.MotionTracker()
        self.run_seq(tr, [(0.0, 0.8)] * 6)
        self.assertEqual(tr.state, "turn")
        self.run_seq(tr, [(0.3, 0.0)] * 6, t0=2.0)
        self.assertEqual(tr.state, "straight")

    def test_stale_data_stops_immediately(self):
        tr = ma.MotionTracker()
        self.run_seq(tr, [(0.3, 0.0)] * 6)
        self.assertEqual(tr.update(5.0, 0.3, 0.0, fresh=False), "stop")


class PlannerTest(unittest.TestCase):
    ON = {"arm_swing_straight": True, "arm_swing_turn": False}

    def test_straight_starts_once_and_stop_stops_once(self):
        p = ma.ArmSwingPlanner()
        self.assertEqual(p.step("stop", self.ON, False), [])
        self.assertEqual(p.step("straight", self.ON, False), [{"cmd": "start", "target": "ALT"}])
        self.assertEqual(p.step("straight", self.ON, False), [])
        self.assertEqual(p.step("stop", self.ON, False), [{"cmd": "stop", "target": "ALL"}])
        self.assertEqual(p.step("stop", self.ON, False), [])

    def test_turn_stops_arms_unless_turn_swing_on(self):
        p = ma.ArmSwingPlanner()
        p.step("straight", self.ON, False)
        self.assertEqual(p.step("turn", self.ON, False), [{"cmd": "stop", "target": "ALL"}])
        both = dict(self.ON, arm_swing_turn=True)
        q = ma.ArmSwingPlanner()
        q.step("straight", both, False)
        self.assertEqual(q.step("turn", both, False), [])      # 旋回中も振る
        self.assertTrue(q.swinging)

    def test_turn_setting_is_meaningless_without_straight(self):
        p = ma.ArmSwingPlanner()
        s = {"arm_swing_straight": False, "arm_swing_turn": True}
        for m in ("straight", "turn", "stop"):
            self.assertEqual(p.step(m, s, False), [])

    def test_estop_stops_and_blocks(self):
        p = ma.ArmSwingPlanner()
        p.step("straight", self.ON, False)
        self.assertEqual(p.step("straight", self.ON, True), [{"cmd": "stop", "target": "ALL"}])
        self.assertEqual(p.step("straight", self.ON, True), [])
        self.assertEqual(p.step("straight", self.ON, False), [{"cmd": "start", "target": "ALT"}])   # 解除後は、動いていれば再開

    def test_turning_setting_off_stops(self):
        p = ma.ArmSwingPlanner()
        p.step("straight", self.ON, False)
        self.assertEqual(p.step("straight", {"arm_swing_straight": False}, False), [{"cmd": "stop", "target": "ALL"}])

    def test_commands_valid_for_arm_controller(self):
        for c in (ma.ARM_START_ALT, ma.ARM_STOP_ALL):
            cmd, why = dc.ArmController.validate(c)
            self.assertEqual((cmd, why), (c, ""))


# ---------------------------------------------------------------- 設定
class StoreTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="motion_actions_")
        self.addCleanup(shutil.rmtree, self.dir, True)
        self.path = str(Path(self.dir) / "m.json")

    def test_defaults_are_all_off(self):
        s = ma.MotionActionsStore(self.path)
        self.assertEqual(s.load(), {"head_action": "none", "arm_swing_straight": False, "arm_swing_turn": False})
        self.assertTrue(s.status()["valid"])

    def test_update_partial_and_persist_across_restart(self):
        s = ma.MotionActionsStore(self.path)
        self.assertTrue(s.update({"arm_swing_straight": True})["ok"])
        self.assertTrue(s.update({"head_action": "greet"})["ok"])
        again = ma.MotionActionsStore(self.path)       # 再起動のかわり
        self.assertEqual(again.load(), {"head_action": "greet", "arm_swing_straight": True, "arm_swing_turn": False})
        self.assertTrue(s.update({"arm_swing_straight": False})["ok"])
        self.assertFalse(s.load()["arm_swing_straight"])
        self.assertEqual(s.load()["head_action"], "greet")

    def test_other_instance_sees_change(self):                # dashboard と director は別インスタンス(別プロセス)
        w, r = ma.MotionActionsStore(self.path), ma.MotionActionsStore(self.path)
        self.assertEqual(r.load()["head_action"], "none")
        w.update({"head_action": "bow"})
        self.assertEqual(r.load()["head_action"], "bow")

    def test_invalid_rejected_and_file_untouched(self):
        s = ma.MotionActionsStore(self.path)
        s.update({"head_action": "look"})
        before = Path(self.path).read_text(encoding="utf-8")
        for bad in ({"head_action": "jump"}, {"head_action": True}, {"arm_swing_straight": "yes"}, {"arm_swing_turn": 1},
                    {"arm_swing_straight": None}, {"unknown": 1}, {}, [], "x", None):
            res = s.update(bad)
            self.assertFalse(res["ok"], bad)
            self.assertEqual(res["kind"], "invalid")
        self.assertEqual(Path(self.path).read_text(encoding="utf-8"), before)

    def test_broken_file_falls_back_to_defaults(self):
        Path(self.path).write_text("{not json", encoding="utf-8")
        s = ma.MotionActionsStore(self.path)
        self.assertEqual(s.load(), ma.DEFAULTS)
        st = s.status()
        self.assertFalse(st["valid"])
        self.assertTrue(st["errors"])
        Path(self.path).write_text(json.dumps({"head_action": "bow", "x": 1}), encoding="utf-8")
        self.assertEqual(ma.MotionActionsStore(self.path).load(), ma.DEFAULTS)
        Path(self.path).write_text('{"head_action": NaN}', encoding="utf-8")
        self.assertEqual(ma.MotionActionsStore(self.path).load(), ma.DEFAULTS)

    def test_file_is_lf_and_not_secret_location(self):
        ma.MotionActionsStore(self.path).update({"arm_swing_turn": True})
        self.assertNotIn(b"\r\n", Path(self.path).read_bytes())
        self.assertNotIn("secret", ma.DEFAULT_FILE)

    def test_head_command_for(self):
        self.assertIsNone(ma.head_command_for("none"))
        self.assertIsNone(ma.head_command_for("jump"))
        self.assertIsNone(ma.head_command_for(None))
        for a in ("bow", "look", "greet"):
            self.assertEqual(ma.head_command_for(a), {"cmd": a})


# ---------------------------------------------------------------- director
class _Odom:
    def __init__(self, v, w):
        self.twist = types.SimpleNamespace(twist=types.SimpleNamespace(
            linear=types.SimpleNamespace(x=v), angular=types.SimpleNamespace(z=w)))


@unittest.skipIf(bd is None, f"behavior_director import失敗: {tb._BD_ERR}")
class DirectorTest(unittest.TestCase):
    make = tb.DirectorTickTests.make
    run_ticks = tb.DirectorTickTests.run_ticks

    def setUp(self):
        self._orig = (bd.Twist, bd.PoseStamped, bd.String, bd.Bool)
        bd.Twist, bd.PoseStamped, bd.String, bd.Bool = tb._Twist, tb._Pose, tb._Str, tb._Bool
        self.tmp = tempfile.mkdtemp(prefix="motion_dir_")
        self.addCleanup(shutil.rmtree, self.tmp, True)

    def tearDown(self):
        bd.Twist, bd.PoseStamped, bd.String, bd.Bool = self._orig

    def node(self, head_action="none", target=True, **kw):
        n = self.make(target=target, **kw)
        n._head_cmd_pub = tb._Pub()
        n._arm_cmd_pub = tb._Pub()
        n._ma_settings = dict(ma.DEFAULTS, head_action=head_action)
        return n

    def heads(self, n):
        return [json.loads(m.data) for m in n._head_cmd_pub.msgs]

    # --- 頭
    def test_default_none_publishes_nothing(self):
        n = self.node("none")
        self.run_ticks(n, 3.0)
        self.assertTrue(n._announce_pub.msgs)               # 呼びかけは従来どおり出る
        self.assertEqual(n._head_cmd_pub.msgs, [])

    def test_each_action_once_per_announce(self):
        for action in ("bow", "look", "greet"):
            n = self.node(action)
            self.run_ticks(n, 3.0)
            self.assertEqual(len(n._announce_pub.msgs), 1)
            self.assertEqual(self.heads(n), [{"cmd": action}], action)    # 呼びかけ1回につき、ちょうど1回

    def test_one_per_announce_when_announced_again(self):
        n = self.node("greet")
        self.run_ticks(n, 65.0)
        self.assertEqual(len(n._announce_pub.msgs), 2)
        self.assertEqual(len(n._head_cmd_pub.msgs), 2)

    def test_not_published_when_announce_not_published(self):
        n = self.node("bow")
        n._last_announce_time_set = True          # 直前に呼びかけた(間隔内)
        self.run_ticks(n, 3.0)
        self.assertEqual(n._announce_pub.msgs, [])
        self.assertEqual(n._head_cmd_pub.msgs, [])

    def test_estop_publishes_nothing(self):
        for which in ("_soft_estop", "_hardware_estop"):
            n = self.node("greet")
            setattr(n, which, True)
            self.run_ticks(n, 3.0)
            self.assertTrue(n._announce_pub.msgs)      # 発話だけは続く(従来どおり)
            self.assertEqual(n._head_cmd_pub.msgs, [], which)

    def test_manual_override_publishes_nothing(self):
        n = self.node("greet")
        n._manual_override_raw = True
        n._last_manual_override_time = n._clock.now()
        n.manual_override_timeout_sec = 1000.0
        self.run_ticks(n, 3.0)
        self.assertEqual(n._head_cmd_pub.msgs, [])

    def test_no_person_publishes_nothing(self):
        n = self.node("bow", target=False)
        self.run_ticks(n, 3.0)
        self.assertTrue(n._announce_pub.msgs)
        self.assertEqual(n._head_cmd_pub.msgs, [])

    # --- 腕ふり(5Hzのtick)
    def swing_node(self, **settings):
        n = self.node()
        n._ma_settings = dict(ma.DEFAULTS, **settings)
        n._ma_tracker = ma.MotionTracker()
        n._ma_planner = ma.ArmSwingPlanner()
        n._ma_odom = None
        n._ma_odom_sub = False                      # 購読は作らない(テスト)
        n._ma_last_load = 1e12                      # ファイルを読みに行かない
        n._ma_store = None
        return n

    def drive(self, n, v, w, seconds):
        import time as _t
        real = _t.monotonic
        base = real()
        try:
            for i in range(int(seconds / 0.2)):
                _t.monotonic = lambda b=base + (i + 1) * 0.2: b
                n._on_ma_odom(_Odom(v, w))
                n._motion_actions_tick()
        finally:
            _t.monotonic = real

    def arms(self, n):
        return [json.loads(m.data) for m in n._arm_cmd_pub.msgs]

    def test_swing_starts_alt_on_straight_and_stops_on_stop(self):
        n = self.swing_node(arm_swing_straight=True)
        self.drive(n, 0.3, 0.0, 2.0)
        self.assertEqual(self.arms(n), [{"cmd": "start", "target": "ALT"}])
        self.drive(n, 0.0, 0.0, 3.0)
        self.assertEqual(self.arms(n)[1:], [{"cmd": "stop", "target": "ALL"}])

    def test_swing_stops_on_turn_in_place(self):
        n = self.swing_node(arm_swing_straight=True)
        self.drive(n, 0.3, 0.0, 2.0)
        self.drive(n, 0.0, 0.8, 2.0)
        self.assertEqual(self.arms(n), [{"cmd": "start", "target": "ALT"}, {"cmd": "stop", "target": "ALL"}])

    def test_swing_continues_in_turn_when_turn_setting_on(self):
        n = self.swing_node(arm_swing_straight=True, arm_swing_turn=True)
        self.drive(n, 0.3, 0.0, 2.0)
        self.drive(n, 0.0, 0.8, 2.0)
        self.assertEqual(self.arms(n), [{"cmd": "start", "target": "ALT"}])

    def test_default_off_never_commands_arm(self):
        n = self.swing_node()
        self.drive(n, 0.3, 0.0, 3.0)
        self.assertEqual(n._arm_cmd_pub.msgs, [])

    def test_estop_stops_and_blocks_swing(self):
        n = self.swing_node(arm_swing_straight=True)
        self.drive(n, 0.3, 0.0, 2.0)
        n._soft_estop = True
        self.drive(n, 0.3, 0.0, 2.0)
        self.assertEqual(self.arms(n), [{"cmd": "start", "target": "ALT"}, {"cmd": "stop", "target": "ALL"}])

    def test_no_odom_means_no_swing_and_turning_setting_off_stops(self):
        n = self.swing_node(arm_swing_straight=True)
        n._motion_actions_tick()
        self.assertEqual(n._arm_cmd_pub.msgs, [])
        self.drive(n, 0.3, 0.0, 2.0)
        n._ma_settings = dict(ma.DEFAULTS)           # 画面でOFFにした
        n._motion_actions_tick()
        self.assertEqual(self.arms(n)[-1], {"cmd": "stop", "target": "ALL"})


# ---------------------------------------------------------------- API・権限
class ApiBase(T.Base):
    def start_ma(self, perms=None, with_store=True):
        T.Bridge.posts = []
        T.Pi.posts = []
        self.teleop = T.FakeTeleop()
        self.store = self.make_store(True, perms)
        self.node, self.clock = H.FakeNode(), H.Clock()
        self.mpath = T.TMP / f"motion_{self.id()}.json"
        if self.mpath.exists():
            self.mpath.unlink()
        self.ma = ma.MotionActionsStore(str(self.mpath)) if with_store else None
        handler = dc.make_dashboard_handler(
            lambda: b"<html></html>", lambda: {}, self.teleop, motion_actions=self.ma,
            auth_username="TL", auth_password="tl-pass", enforce_single_controller=False, account_store=self.store,
            ephemeral=T.eo.EphemeralOverrides(None))
        self.srv, self.port = T.serve(handler)
        self.base = f"http://127.0.0.1:{self.port}"
        self.addCleanup(self._stop)
        self.admin = self.cookie("TL", "tl-pass")
        self.op = self.cookie("kari-op", T.OP_PASSWORD)
        self.guest = self.cookie("guest", "")


class ApiTest(ApiBase):
    URL = "/api/motion_actions"

    def test_get_requires_login_guest_can_read(self):
        self.start_ma()
        self.assertEqual(self.call("GET", self.URL)[0], 401)
        for ck in (self.guest, self.op, self.admin):
            code, d = self.call("GET", self.URL, ck=ck)
            self.assertEqual(code, 200)
            self.assertEqual((d["head_action"], d["arm_swing_straight"], d["arm_swing_turn"]), ("none", False, False))
            self.assertTrue(d["valid"])

    def test_admin_changes_and_persists(self):
        self.start_ma()
        self.assertEqual(self.call("POST", self.URL, {"arm_swing_straight": True}, self.admin)[0], 200)
        self.assertEqual(self.call("POST", self.URL, {"head_action": "bow"}, self.admin)[0], 200)
        d = self.call("GET", self.URL, ck=self.guest)[1]
        self.assertEqual((d["head_action"], d["arm_swing_straight"], d["arm_swing_turn"]), ("bow", True, False))
        self.assertEqual(ma.MotionActionsStore(str(self.mpath)).load()["head_action"], "bow")   # ファイルに残る(再起動後も)
        self.assertEqual(self.node.published, [])      # 設定を保存するだけ。モーターには何も送らない

    def test_invalid_is_400_and_nothing_saved(self):
        self.start_ma()
        for body in ({}, {"head_action": "jump"}, {"arm_swing_straight": "true"}, {"arm_swing_turn": 1}, {"x": 1}):
            code, d = self.call("POST", self.URL, body, self.admin)
            self.assertEqual((code, d["error"]), (400, "bad_request"), body)
        self.assertFalse(self.mpath.exists())

    def test_guest_forbidden(self):
        self.start_ma()
        code, d = self.call("POST", self.URL, {"arm_swing_straight": True}, self.guest)
        self.assertEqual((code, d["error"]), (403, "guest_read_only"))
        self.assertEqual(self.call("POST", self.URL, {"arm_swing_straight": True})[0], 401)
        self.assertFalse(self.mpath.exists())

    def test_operator_needs_arm_control_for_swing_and_head_control_for_head(self):
        self.start_ma()
        code, d = self.call("POST", self.URL, {"arm_swing_straight": True}, self.op)
        self.assertEqual((code, d["error"], d["missing"]), (403, "forbidden_capability", ["arm.control"]))
        code, d = self.call("POST", self.URL, {"head_action": "greet"}, self.op)
        self.assertEqual((code, d["error"], d["missing"]), (403, "forbidden_capability", ["head.control"]))
        self.assertFalse(self.mpath.exists())

    def test_operator_with_grant(self):
        self.start_ma(perms=["arm.control"])
        self.assertEqual(self.call("POST", self.URL, {"arm_swing_turn": True}, self.op)[0], 200)
        self.assertEqual(self.call("POST", self.URL, {"head_action": "greet"}, self.op)[0], 403)   # 頭は head.control が別に要る
        self.start_ma(perms=["head.control"])
        self.assertEqual(self.call("POST", self.URL, {"head_action": "greet"}, self.op)[0], 200)
        self.assertEqual(self.call("POST", self.URL, {"arm_swing_turn": True}, self.op)[0], 403)

    def test_mixed_patch_needs_both(self):
        self.start_ma(perms=["arm.control"])
        code, d = self.call("POST", self.URL, {"arm_swing_straight": True, "head_action": "bow"}, self.op)
        self.assertEqual((code, d["missing"]), (403, ["head.control"]))

    def test_allowed_in_estop_because_nothing_moves(self):
        self.start_ma()
        self.teleop.soft_estop_engaged = True
        self.assertEqual(self.call("POST", self.URL, {"arm_swing_straight": True}, self.admin)[0], 200)

    def test_not_available_without_store(self):
        self.start_ma(with_store=False)
        self.assertEqual(self.call("GET", self.URL, ck=self.admin)[0], 404)
        self.assertEqual(self.call("POST", self.URL, {"arm_swing_straight": True}, self.admin)[0], 404)

    def test_head_command_accepts_bow_and_look(self):
        # ボタン(お辞儀だけ・左右を見回すだけ)が使う /api/head/command。同じ作法(head.control、緊急停止中は409、1回だけ発行)
        T.Bridge.posts = []
        node, clock = H.FakeNode(), H.Clock()
        self.teleop = T.FakeTeleop()
        self.store = self.make_store(True, None)
        head = dc.HeadController(node, clock=clock)
        handler = dc.make_dashboard_handler(
            lambda: b"<html></html>", lambda: {}, self.teleop, head=head, auth_username="TL", auth_password="tl-pass",
            enforce_single_controller=False, account_store=self.store, ephemeral=T.eo.EphemeralOverrides(None))
        self.srv, self.port = T.serve(handler)
        self.base = f"http://127.0.0.1:{self.port}"
        self.addCleanup(self._stop)
        admin, op = self.cookie("TL", "tl-pass"), self.cookie("kari-op", T.OP_PASSWORD)
        for c in ("bow", "look", "greet"):
            self.assertEqual(self.call("POST", "/api/head/command", {"cmd": c}, admin), (200, {"ok": True}))
        self.assertEqual([json.loads(d) for _, d in node.published], [{"cmd": "bow"}, {"cmd": "look"}, {"cmd": "greet"}])
        self.assertEqual(self.call("POST", "/api/head/command", {"cmd": "bow"}, op)[0], 403)
        self.teleop.soft_estop_engaged = True
        self.assertEqual(self.call("POST", "/api/head/command", {"cmd": "look"}, admin)[0], 409)
        self.assertEqual(len(node.published), 3)


class RolesTest(unittest.TestCase):
    def test_rule(self):
        r = roles.required_capabilities
        self.assertEqual(r("POST", "/api/motion_actions", {"arm_swing_straight": True}), ["arm.control"])
        self.assertEqual(r("POST", "/api/motion_actions", {"arm_swing_turn": False}), ["arm.control"])
        self.assertEqual(r("POST", "/api/motion_actions", {"head_action": "none"}), ["head.control"])
        self.assertEqual(set(r("POST", "/api/motion_actions", {"head_action": "bow", "arm_swing_turn": True})), {"arm.control", "head.control"})
        self.assertEqual(r("POST", "/api/motion_actions", {}), ["arm.control"])
        self.assertEqual(r("POST", "/api/motion_actions", None), ["arm.control"])

    def test_tables_valid_and_no_new_always_allowed_cap(self):
        roles.validate_tables()
        self.assertNotIn("arm.control", roles.role_caps(roles.ROLE_OPERATOR))
        self.assertNotIn("head.control", roles.role_caps(roles.ROLE_RESTRICTED))


# ---------------------------------------------------------------- 画面
PAGES = L.pages()
PC = PAGES["HTML"]
PC_MARKUP, PC_JS, PC_SCRIPTS = L.split(PC)

IDS = ["headGreetBtn", "headBowOnlyBtn", "headLookBtn", "motionActCard", "maBadge", "maSwingStraight", "maSwingTurn",
       "maHeadAction", "maHint", "maArmCtl", "maHeadCtl"]


class PageTest(unittest.TestCase):
    def test_ids_exist_once(self):
        for i in IDS:
            self.assertEqual(len(re.findall(r'id="%s"' % i, PC_MARKUP)), 1, i)

    def test_head_buttons_are_named_and_in_control_area(self):
        ctl = PC_MARKUP[PC_MARKUP.index('id="headCtl"'):PC_MARKUP.index('id="headHint"')]
        for text in ("左右を見てお辞儀", "お辞儀だけ", "左右を見回すだけ"):
            self.assertIn(text, ctl)
        self.assertNotIn("GREET", ctl)
        for i in ("headGreetBtn", "headBowOnlyBtn", "headLookBtn"):
            self.assertIn('id="%s"' % i, ctl)
        self.assertRegex(PC_MARKUP, r'data-cap="head\.stop"[^>]*>\s*<button id="headStopBtn"[^>]*>止める</button>')   # 止める(既存)

    def test_buttons_use_line_icons_not_emoji(self):
        card = PC_MARKUP[PC_MARKUP.index('id="grpHead"'):PC_MARKUP.index('id="grpRules"')]
        for i in ("headGreetBtn", "headBowOnlyBtn", "headLookBtn"):
            tag = re.search(r'<button id="%s".*?</button>' % i, card, re.S).group(0)
            self.assertIn("<svg", tag, i)
        self.assertNotRegex(card, "[!!\U0001F300-\U0001FAFF☀-➿]")
        self.assertNotRegex(card, r'<svg[^>]*fill="(?!none)')

    def test_js_posts_bow_look_and_motion_actions(self):
        for needle in ('cmd: "bow"', 'cmd: "look"', 'cmd: "greet"', "/api/motion_actions", "NKField.poll(fetchMa, 2000)",
                       "arm_swing_straight", "arm_swing_turn", "head_action"):
            self.assertIn(needle, PC_JS, needle)

    def test_settings_card_capability_marks_and_defaults(self):
        card = PC_MARKUP[PC_MARKUP.index('id="motionActCard"'):PC_MARKUP.index('id="maHint"')]
        arm_at, head_at = card.index('id="maArmCtl"'), card.index('id="maHeadCtl"')
        self.assertIn('data-cap="arm.control"', card[arm_at - 40:arm_at + 20])
        self.assertIn('data-cap="head.control"', card[head_at - 40:head_at + 20])
        arm_part = card[arm_at:head_at]
        self.assertIn('id="maSwingStraight"', arm_part)
        self.assertIn('id="maSwingTurn"', arm_part)
        self.assertNotIn("checked", arm_part.replace("checkbox", ""))    # 既定はOFF
        self.assertIn("直進中に、腕を振る", card)
        self.assertIn("旋回中も、腕を振る", card)
        self.assertIn('<option value="none">', card)
        self.assertEqual(re.findall(r'<option value="(\w+)"', card), ["none", "greet", "bow", "look"])

    def test_no_raspi_wording(self):
        card = PC_MARKUP[PC_MARKUP.index('id="grpHead"'):PC_MARKUP.index('id="grpRules"')]
        js = PC_JS[PC_JS.index("腕ふり・呼びかけ時の頭の動きの設定"):]
        for text in (card, js[:6000]):
            for w in ("ラズパイ", "ラズベリー", "Raspberry", "raspi", "Raspi"):
                self.assertNotIn(w, text, w)

    @unittest.skipUnless(NODE, "node が無い")
    def test_scripts_pass_node_check(self):
        for i, js in enumerate(PC_SCRIPTS):
            with tempfile.TemporaryDirectory() as d:
                p = Path(d) / f"s{i}.js"
                p.write_text(js, encoding="utf-8")
                r = subprocess.run([NODE, "--check", str(p)], capture_output=True, text=True)
                self.assertEqual(r.returncode, 0, r.stderr[:500])


if __name__ == "__main__":
    unittest.main()
