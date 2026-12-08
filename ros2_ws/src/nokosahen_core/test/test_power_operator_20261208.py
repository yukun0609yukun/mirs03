"""ADMIN_ACCOUNT用の「強い操作アカウント」power_operator のテスト(2026-12-08、docs/accounts.md)。

power_operator = TL(admin)に近い広さで画面を操作できるが、**書き込みはすべて一時的(永続化しない)**。例外は地図の作成・保存だけ。
確認すること:
 (a) 許可された操作を実行できる
 (b) その書き込みが永続化されない(ディスクに残らない・台帳はメモリ上だけ・再インスタンス化で消える)
 (c) 地図の作成/停止/保存/リセットだけは通る(永続はそれぞれの実装側。ここでは「通る」ことと、他の地図系が通らないこと)
 (d) 許可しない操作(永続化するもの・管理者専用)は403
 (e) TL(admin)・guest・restricted・他のoperatorの動作が変わっていない

実行: python ros2_ws/src/nokosahen_core/test/test_power_operator_20261208.py
"""
import json
import sys
import time
import types
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import test_account_roles_http as t  # noqa: E402  (スタブ注入・偽サーバー・http()を流用)

dc, roles, acc, eo = t.dc, t.roles, t.acc, t.eo
serve, http = t.serve, t.http
POWER_PW = "power-pass-123"
POWER_HASH = acc.hash_password(POWER_PW, n=2 ** 10)


# ---------------------------------------------------------------------------
# 1. 権限表(roles)
# ---------------------------------------------------------------------------
# 全APIについて、power_operator の期待: 許可=True / 403=False(ここに無い書き込みAPIは未分類=403)
POWER_EXPECT = {
    # 音声・表示・メニュー(付与可能。一時的に実装済み)
    "/api/voice_levels": ({"speech_volume": 1.0}, True),
    "/api/voice_master": ({"enabled": True}, True),
    "/api/bgm": ({"enabled": True}, True),
    "/api/voice_settings/save": ({"announce": {}, "voice": {}}, True),
    "/api/voice_settings/preview": ({}, True),
    "/api/voice_settings/speak": ({}, True),
    "/api/announce_events/test": ({}, True),
    "/api/pr_intro/test": ({}, True),
    "/api/survey/mode": ({"mode": "survey"}, True),
    "/api/survey/ocr_mock": ({"action": "reset"}, True),
    "/api/menu/edit": ({}, True),
    "/api/manual_person_guard": ({"enabled": True}, True),
    "/api/exhibit_demo": ({"enabled": True}, True),
    "/api/talk/command": ({"cmd": "accept", "enabled": True}, True),
    "/api/arm/command": ({"cmd": "goto", "deg": 10}, True),
    "/api/head/command": ({"cmd": "bow"}, True),
    # 走行系(メモリ上・実行時のみ)
    "/api/teleop": ({}, True),
    "/api/speed_settings": ({"manual_linear_mps": 0.3}, True),
    "/api/pid_gains": ({}, True),
    "/api/drive_test": ({}, True),
    "/api/exploration/start": ({}, True),
    "/api/exploration/stop": ({}, True),
    "/api/resume_autonomy": ({}, True),
    "/api/goal": ({}, True),
    "/api/pins/goto": ({}, True),
    "/api/wall_escape/trigger": ({}, True),
    "/api/global_localization": ({}, True),
    "/api/initial_pose": ({}, True),
    "/api/recommend_enabled": ({"enabled": True}, True),
    "/api/idle_wiggle": ({"enabled": True}, True),
    "/api/person_interaction": ({"enabled": True}, True),
    "/api/scan_enabled": ({"enabled": True}, True),
    "/api/face_enabled": ({"enabled": True}, True),
    "/api/force_demo": ({}, True),
    # 地図の作成・保存(唯一の永続の例外)と読み込み
    "/api/mapping/start": ({}, True),
    "/api/mapping/stop": ({}, True),
    "/api/mapping/save": ({"name": "x"}, True),
    "/api/mapping/reset": ({}, True),
    "/api/mapping/load": ({"name": "x"}, True),
    # 緊急停止・止める方向
    "/api/soft_estop": ({"engaged": True}, True),
    "/api/goal/cancel": ({}, True),
    "/api/schedule/stop": ({}, True),
    # ---- 許可しない: 永続化するもの ----
    "/api/pins/add": ({}, False),
    "/api/pins/update": ({}, False),
    "/api/pins/delete": ({}, False),
    "/api/map_view/set": ({}, False),
    "/api/map_view/estimate": ({}, False),
    "/api/map_view/save": ({}, False),
    "/api/boundary/set": ({}, False),
    "/api/boundary/clear": ({}, False),
    "/api/keepout_zones/add": ({}, False),
    "/api/keepout_zones/remove": ({}, False),
    "/api/keepout_zones/clear": ({}, False),
    "/api/behavior_rules/save": ({}, False),
    "/api/behavior_rules/reload": ({}, False),
    "/api/behavior_tree": ({}, False),
    "/api/behavior_tree/validate": ({}, False),
    "/api/behavior_tree/reset": ({}, False),
    "/api/schedule": ({}, False),
    "/api/schedule/preview": ({}, False),
    "/api/schedule/run": ({}, False),
    "/api/announce_events": ({}, False),
    "/api/pr_intro": ({}, False),
    "/api/pr_intro/prepare": ({}, False),
    "/api/ocr/profile": ({}, False),
    "/api/ocr/autotune": ({}, False),
    "/api/crowd_background/calibrate": ({}, False),
    "/api/checkout_cam_assign": ({}, False),
    "/api/step_response/run": ({}, False),
    "/api/motion_actions": ({"arm_swing_straight": True}, False),
    "/api/display/devices": ({"op": "set"}, False),
    "/api/survey/auto": ({"enabled": True}, False),
    # ---- 許可しない: 管理者専用・戻す概念が無い ----
    "/api/accounts/permissions": ({"operator_permissions": []}, False),
    "/api/ephemeral/clear": ({}, False),
    "/api/system/shutdown": ({}, False),  # operator_permissions に system.shutdown が無いとき
}


class PowerRoleTable(unittest.TestCase):
    def test_every_api_is_covered(self):
        """API_RULES の全てのAPIがこの表にある(新しいAPIが足されたら、power_operatorに許すか決めて表へ足す)。"""
        covered = set(POWER_EXPECT)
        missing = {p for (m, p) in roles.API_RULES if m == "POST"} - covered - {"/api/logout"}
        self.assertEqual(missing, set(), "power_operator の期待表に無いAPI")

    def test_power_table(self):
        for path, (body, want) in POWER_EXPECT.items():
            dec = roles.authorize(roles.ROLE_POWER, [], "POST", path, body)
            self.assertEqual(dec.allowed, want, (path, dec))

    def test_unclassified_api_is_denied(self):
        dec = roles.authorize(roles.ROLE_POWER, [], "POST", "/api/not_in_table", {})
        self.assertFalse(dec.allowed)
        self.assertTrue(dec.admin_only)

    def test_arm_save_blocked_but_other_arm_commands_allowed(self):
        for cmd, want in (("save", False), ("defaults", False), ("load", True), ("start", True), ("goto", True),
                          ("home", True), ("jog", True), ("stop", True)):
            dec = roles.authorize(roles.ROLE_POWER, [], "POST", "/api/arm/command", {"cmd": cmd})
            self.assertEqual(dec.allowed, want, cmd)
        # 他のoperator(arm.controlを許可されたもの)の動作は従来どおり(saveも通る=変えていない)
        dec = roles.authorize(roles.ROLE_OPERATOR, ["arm.control"], "POST", "/api/arm/command", {"cmd": "save"})
        self.assertTrue(dec.allowed)

    def test_persistent_caps_cannot_be_granted(self):
        granted, problems = roles.sanitize_operator_permissions(["persist.arm_save", "persist.motion_actions", "voice.levels"])
        self.assertEqual(granted, {"voice.levels"})
        self.assertEqual(len(problems), 2)
        have = roles.role_caps(roles.ROLE_POWER, ["persist.arm_save", "schedule.run"])
        self.assertFalse(have & roles.PERSISTENT_BLOCKED_CAPS)
        # 許可リストに schedule.run があっても、永続化(木のファイルの上書き)のため止まる
        self.assertFalse(roles.authorize(roles.ROLE_POWER, ["schedule.run"], "POST", "/api/schedule/run", {}).allowed)

    def test_shutdown_only_when_listed(self):
        self.assertFalse(roles.authorize(roles.ROLE_POWER, [], "POST", "/api/system/shutdown", {}).allowed)
        self.assertTrue(roles.authorize(roles.ROLE_POWER, ["system.shutdown"], "POST", "/api/system/shutdown", {}).allowed)
        # 未保存の地図を捨てて終了する選択は、許可リストがあってもadmin専用
        self.assertFalse(roles.authorize(roles.ROLE_POWER, ["system.shutdown"], "POST", "/api/system/shutdown",
                                         {"discard_map": True}).allowed)

    def test_estop_both_directions(self):
        self.assertTrue(roles.authorize(roles.ROLE_POWER, [], "POST", "/api/soft_estop", {"engaged": True}).allowed)
        self.assertTrue(roles.authorize(roles.ROLE_POWER, [], "POST", "/api/soft_estop", {"engaged": False}).allowed)

    def test_power_never_has_admin_core(self):
        have = roles.role_caps(roles.ROLE_POWER, [])
        for cap in ("accounts.manage", "ephemeral.manage", "system.secrets", "robot.estop_config", "map.pins_edit",
                    "map.boundary", "map.keepout", "map.view", "behavior.tree_edit", "behavior.rules_edit",
                    "system.shutdown_discard_map", "system.single_controller", "admin.unclassified"):
            self.assertNotIn(cap, have, cap)
        self.assertTrue(roles.ROLE_BASE_CAPS[roles.ROLE_OPERATOR] <= have)
        self.assertTrue(have <= roles.ROLE_BASE_CAPS[roles.ROLE_ADMIN])

    def test_other_roles_unchanged(self):
        # TL(admin)は全て通る
        for path, (body, _want) in POWER_EXPECT.items():
            self.assertTrue(roles.authorize(roles.ROLE_ADMIN, [], "POST", path, body).allowed, path)
        # 他のoperator(許可なし): 走行・地図作成・ピン・速度などは従来どおり403、止める方向と既定の権限だけ通る
        op_allowed = {"/api/soft_estop", "/api/goal/cancel", "/api/schedule/stop", "/api/teleop", "/api/face_enabled",
                      "/api/mapping/load", "/api/initial_pose", "/api/talk/command"}
        for path, (body, _want) in POWER_EXPECT.items():
            dec = roles.authorize(roles.ROLE_OPERATOR, [], "POST", path, body)
            if path == "/api/arm/command":
                self.assertFalse(dec.allowed)  # goto は arm.control が要る
                continue
            if path == "/api/head/command":
                self.assertFalse(dec.allowed)
                continue
            self.assertEqual(dec.allowed, path in op_allowed, path)
        # restricted(restricted_account)・viewer(guest): 速度・地図作成・ピン・音量は従来どおり不可
        for path in ("/api/speed_settings", "/api/mapping/start", "/api/pins/add", "/api/voice_levels"):
            self.assertFalse(roles.authorize(roles.ROLE_RESTRICTED, [], "POST", path, {}).allowed, path)
            self.assertFalse(roles.authorize(roles.ROLE_VIEWER, [], "POST", path, {}).allowed, path)
        self.assertTrue(roles.authorize(roles.ROLE_RESTRICTED, [], "POST", "/api/teleop", {}).allowed)
        self.assertFalse(roles.authorize(roles.ROLE_RESTRICTED, [], "POST", "/api/soft_estop", {"engaged": False}).allowed)

    def test_role_sets_unchanged(self):
        # operator / restricted / viewer の基本権限は、power_operator を足しても変わらない(固定の期待値)
        self.assertEqual(roles.ROLE_BASE_CAPS[roles.ROLE_VIEWER], frozenset())
        self.assertEqual(roles.ROLE_BASE_CAPS[roles.ROLE_RESTRICTED], frozenset({
            "session.logout", "safe.estop_engage", "robot.manual_drive", "behavior.face_switch", "arm.stop", "head.stop",
            "talk.stop", "demo.stop"}))
        self.assertEqual(roles.ROLE_BASE_CAPS[roles.ROLE_OPERATOR], roles.SAFE_FOR_ALL | roles.ROLE_DEFAULT)
        self.assertFalse(roles.ROLE_BASE_CAPS[roles.ROLE_OPERATOR] & roles.PERSISTENT_BLOCKED_CAPS)


# ---------------------------------------------------------------------------
# 2. アカウント定義(role: power_operator)
# ---------------------------------------------------------------------------
class PowerAccounts(unittest.TestCase):
    def store(self, role, extra=""):
        n = time.monotonic_ns()
        af = t.TMP / f"acc_power_{n}.yaml"
        af.write_text(f'accounts:\n  - username: "ADMIN_ACCOUNT"\n    role: {role}\n    password_hash: "{POWER_HASH}"\n'
                      f'    enabled: true\n{extra}', encoding="utf-8")
        return acc.AccountStore(accounts_path=str(af), permissions_path=str(t.TMP / f"perm_power_{n}.json"))

    def test_role_power_operator_is_accepted(self):
        s = self.store("power_operator")
        self.assertEqual(s.problems, [])
        self.assertEqual(s.role_of("ADMIN_ACCOUNT"), roles.ROLE_POWER)
        self.assertTrue(s.verify_operator("ADMIN_ACCOUNT", POWER_PW))
        self.assertFalse(s.verify_operator("ADMIN_ACCOUNT", "wrong"))

    def test_role_operator_still_operator(self):
        self.assertEqual(self.store("operator").role_of("ADMIN_ACCOUNT"), roles.ROLE_OPERATOR)

    def test_role_admin_in_accounts_is_still_rejected(self):
        s = self.store("admin")
        self.assertTrue(any("role: operator か role: power_operator" in p for p in s.problems))
        self.assertEqual(s.role_of("ADMIN_ACCOUNT"), roles.ROLE_VIEWER)  # 弾かれた名前は閲覧のみ(昇格しない)

    def test_disabled_power_operator_is_viewer(self):
        n = time.monotonic_ns()
        af = t.TMP / f"acc_power_dis_{n}.yaml"
        af.write_text(f'accounts:\n  - username: "ADMIN_ACCOUNT"\n    role: power_operator\n    password_hash: "{POWER_HASH}"\n'
                      '    enabled: false\n', encoding="utf-8")
        s = acc.AccountStore(accounts_path=str(af), permissions_path=str(t.TMP / f"perm_pd_{n}.json"))
        self.assertEqual(s.role_of("ADMIN_ACCOUNT"), roles.ROLE_VIEWER)


# ---------------------------------------------------------------------------
# 3. 実サーバー結合(PC版ハンドラ)
# ---------------------------------------------------------------------------
class FakeTeleop2(t.FakeTeleop):
    linear_speed = 0.4
    angular_speed = 1.0
    manual_person_guard = False

    def set_max_speed(self, linear, angular):
        if linear is not None:
            self.linear_speed = linear
        if angular is not None:
            self.angular_speed = angular

    def deactivate_goal_mode(self):
        pass

    def publish_manual_override(self, v):
        pass


class Rec:
    """呼び出しを記録するだけの替え玉(未知のメソッド名はすべて記録して (True, 'ok') を返す)。"""

    def __init__(self, **fixed):
        self.calls = []
        self._fixed = fixed

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)

        def fn(*a, **k):
            self.calls.append((name, a, k))
            if name in self._fixed:
                return self._fixed[name]
            return True, "ok"
        return fn


class FakeArm:
    def __init__(self):
        self.sent = []

    def validate(self, data):
        return (dict(data), "") if isinstance(data, dict) and data.get("cmd") else (None, "bad")

    def send(self, cmd):
        self.sent.append(cmd)


class FakeMotion:
    def __init__(self):
        self.calls = []

    def update(self, data):
        self.calls.append(data)
        return {"ok": True, "settings": {}}


class PowerHttp(t.Base):
    def setUp(self):
        t.Bridge.posts = []
        t.Pi.posts = []
        t.Pi.mode = "customer"
        n = time.monotonic_ns()
        self.tmp = t.TMP / f"power_{n}"
        self.tmp.mkdir()
        af = self.tmp / "accounts.yaml"
        af.write_text(
            'accounts:\n'
            f'  - username: "ADMIN_ACCOUNT"\n    role: power_operator\n    password_hash: "{POWER_HASH}"\n    enabled: true\n'
            f'  - username: "kari-op"\n    role: operator\n    password_hash: "{t.OP_HASH}"\n    enabled: true\n'
            '\noperator_permissions: []\n', encoding="utf-8")
        self.store = acc.AccountStore(accounts_path=str(af), permissions_path=str(self.tmp / "perm.json"))
        self.journal = self.tmp / "journal.json"
        self.eph = eo.EphemeralOverrides(str(self.journal))
        self.teleop = FakeTeleop2()
        self.lc, self.mapping, self.loc = Rec(), Rec(), Rec()
        self.pid, self.explore, self.pins, self.boundary = Rec(), Rec(), Rec(), Rec()
        self.arm, self.motion = FakeArm(), FakeMotion()
        self.nav_file = self.tmp / "nav_speed.json"
        self.nav = __import__("nokosahen_core.nav_speed", fromlist=["x"]).NavSpeedController(
            client=None, save_path=str(self.nav_file))
        self.ann = t.AnnounceSettingsStore(str(self.tmp / "announce.json"))
        vs = t.VoiceSettingsController(self.ann, t.VoiceSettingsProxy(self.bridge_url))
        handler = dc.make_dashboard_handler(
            lambda: b"<html></html>", lambda: {}, self.teleop,
            bgm=t.BgmProxy(self.bridge_url), voice_master=t.VoiceMasterProxy(self.bridge_url),
            voice_levels=t.VoiceLevelsProxy(self.bridge_url), survey_admin=t.SurveyAdminProxy(self.pi_url),
            voice_settings=vs, nav_speed=self.nav, pid_gains=self.pid, frontier_explorer=self.explore,
            pins=self.pins, boundary=self.boundary, arm=self.arm, motion_actions=self.motion,
            map_lifecycle=self.lc, mapping=self.mapping, localization=self.loc,
            auth_username="TL", auth_password="tl-pass", enforce_single_controller=False,
            account_store=self.store, ephemeral=self.eph)
        self.srv, port = serve(handler)
        self.base = f"http://127.0.0.1:{port}"
        self.addCleanup(lambda: (self.srv.shutdown(), self.srv.server_close()))

    def cookie(self, user, pw):
        code, d, c = http("POST", self.base + "/api/login", {"username": user, "password": pw})
        self.assertEqual(code, 200, (user, d))
        return c.split(";")[0]

    def post(self, path, body, ck):
        code, d, _ = http("POST", self.base + path, body, ck)
        return code, d

    # --- (a)(d) 許可された操作が通り、許可しない操作は403 ---
    def test_allowed_and_denied_over_http(self):
        ck = self.cookie("ADMIN_ACCOUNT", POWER_PW)
        allowed = [
            ("/api/speed_settings", {"manual_linear_mps": 0.3}),
            ("/api/pid_gains", {k: 1.0 for k in (
                "rkp_fwd", "rki_fwd", "rkd_fwd", "rkp_bwd", "rki_bwd", "rkd_bwd",
                "lkp_fwd", "lki_fwd", "lkd_fwd", "lkp_bwd", "lki_bwd", "lkd_bwd")}),
            ("/api/exploration/start", {}),
            ("/api/resume_autonomy", {}),
            ("/api/mapping/start", {}), ("/api/mapping/stop", {}), ("/api/mapping/save", {"name": "x"}),
            ("/api/mapping/reset", {}), ("/api/mapping/load", {"name": "x"}),
            ("/api/global_localization", {}),
            ("/api/arm/command", {"cmd": "goto", "deg": 10}),
            ("/api/soft_estop", {"engaged": True}),
            ("/api/soft_estop", {"engaged": False}),
        ]
        for path, body in allowed:
            code, d = self.post(path, body, ck)
            self.assertNotEqual(code, 403, (path, d))
            self.assertNotEqual(code, 401, path)
        denied = [
            ("/api/pins/add", {}), ("/api/boundary/set", {}), ("/api/keepout_zones/add", {}),
            ("/api/behavior_tree", {}), ("/api/behavior_rules/save", {}), ("/api/map_view/save", {}),
            ("/api/map_view/set", {"angle_deg": 5}), ("/api/motion_actions", {"arm_swing_straight": True}),
            ("/api/arm/command", {"cmd": "save"}), ("/api/arm/command", {"cmd": "defaults"}),
            ("/api/step_response/run", {}), ("/api/schedule/run", {}), ("/api/display/devices", {"op": "delete", "id": "x"}),
            ("/api/survey/auto", {"enabled": True}), ("/api/accounts/permissions", {"operator_permissions": ["voice.levels"]}),
            ("/api/ephemeral/clear", {}), ("/api/system/shutdown", {}), ("/api/crowd_background/calibrate", {}),
            ("/api/checkout_cam_assign", {}), ("/api/not_in_table", {}),
        ]
        for path, body in denied:
            code, d = self.post(path, body, ck)
            self.assertEqual(code, 403, (path, body, code))
        # 呼ばれたのは許可したものだけ(拒否したものは実装側へ届いていない)
        self.assertEqual(self.pins.calls, [])
        self.assertEqual(self.boundary.calls, [])
        self.assertEqual(self.motion.calls, [])
        self.assertEqual(self.arm.sent, [{"cmd": "goto", "deg": 10}])
        self.assertEqual([c[0] for c in self.mapping.calls], ["save_map"])
        self.assertEqual([c[0] for c in self.lc.calls], ["start_mapping", "stop", "reset", "load_map"])
        # 永続化する操作の403は理由つき(画面に出せる)
        _c, d = self.post("/api/arm/command", {"cmd": "save"}, ck)
        self.assertIn("永続的", d["message"])
        self.assertIn("persist.arm_save", d["missing"])
        _c, d = self.post("/api/accounts/permissions", {"operator_permissions": []}, ck)
        self.assertIn("管理者のみ", d["message"])

    def test_shutdown_denied_even_with_listed_perm_when_discarding_map(self):
        ck = self.cookie("ADMIN_ACCOUNT", POWER_PW)
        code, _d = self.post("/api/system/shutdown", {"discard_map": True}, ck)
        self.assertEqual(code, 403)

    # --- (b) 一時的: ディスクに残らない ---
    def test_speed_change_is_not_remembered_on_disk(self):
        ck = self.cookie("ADMIN_ACCOUNT", POWER_PW)
        code, d = self.post("/api/speed_settings", {"nav_max_speed_mps": 0.4}, ck)
        self.assertEqual(code, 409)  # Nav2未起動(テスト環境)。TLなら「記憶」ファイルを書く場面
        self.assertFalse(self.nav_file.exists(), "power_operatorの速度はNav2未起動でも記憶ファイルを書かない")
        self.assertFalse(d["nav"].get("saved_for_next_launch"))
        # TL(admin)は従来どおり記憶する(動作が変わっていない)
        tl = self.cookie("TL", "tl-pass")
        self.post("/api/speed_settings", {"nav_max_speed_mps": 0.4}, tl)
        self.assertTrue(self.nav_file.exists())

    def test_voice_writes_are_ephemeral_and_not_persisted(self):
        ck = self.cookie("ADMIN_ACCOUNT", POWER_PW)
        t.Bridge.posts = []
        code, _d = self.post("/api/voice_levels", {"speech_volume": 1.5}, ck)
        self.assertEqual(code, 200)
        code, _d = self.post("/api/voice_master", {"enabled": False}, ck)
        self.assertEqual(code, 200)
        posts = [(p, d) for p, d in t.Bridge.posts if p in ("/voice_levels", "/voice_master")]
        self.assertEqual(len(posts), 2)
        for _p, d in posts:
            self.assertIs(d.get("persist"), False, "2台目へは persist:false(保存しない)で送る")
        rows = {r["item"]: r for r in self.eph.items()}
        self.assertEqual(rows["voice_levels.speech_volume"]["by"], "ADMIN_ACCOUNT")
        self.assertEqual(rows["voice_master.enabled"]["value"], False)
        # 台帳はメモリ上だけ: 再起動相当(新しいインスタンス)で空になる。復元ジャーナルを持つのは外部に実値が書かれる項目だけ
        again = eo.EphemeralOverrides(str(self.journal))
        self.assertEqual(again.count(), 0)
        self.assertEqual(again.pending_restore_count(), 0)

    def test_display_mode_is_journaled_and_restored(self):
        ck = self.cookie("ADMIN_ACCOUNT", POWER_PW)
        code, _d = self.post("/api/survey/mode", {"mode": "survey"}, ck)
        self.assertEqual(code, 200)
        self.assertEqual(t.Pi.mode, "survey")
        self.assertTrue(self.journal.exists())  # 戻すための記録(baseline)。設定値そのものではない
        doc = json.loads(self.journal.read_text(encoding="utf-8"))
        self.assertEqual(doc["entries"]["display.survey_mode"]["baseline"], "customer")
        # 再起動相当: ジャーナルから復元して元に戻る
        again = eo.EphemeralOverrides(str(self.journal))
        self.assertEqual(again.pending_restore_count(), 1)
        restorers = eo.build_restorers(survey_admin=t.SurveyAdminProxy(self.pi_url), guard_survey_active=False)
        done, remaining = again.restore_pending(restorers)
        self.assertEqual((done, remaining), (1, 0))
        self.assertEqual(t.Pi.mode, "customer")

    def test_no_new_files_for_power_writes_except_journal_and_map(self):
        """power_operatorが一通り操作しても、一時ディレクトリに増えるのは(戻すための)ジャーナルだけ。"""
        before = {p.name for p in self.tmp.iterdir()}
        ck = self.cookie("ADMIN_ACCOUNT", POWER_PW)
        for path, body in (
            ("/api/speed_settings", {"manual_linear_mps": 0.3, "nav_max_speed_mps": 0.3}),
            ("/api/voice_levels", {"speech_volume": 1.0}), ("/api/voice_master", {"enabled": True}),
            ("/api/exploration/start", {}), ("/api/mapping/start", {}),
        ):
            self.post(path, body, ck)
        after = {p.name for p in self.tmp.iterdir()}
        self.assertEqual(after - before, set())

    # --- (c) 地図: 作成・停止・保存・リセットは通る(永続は実装側)。ピン・向き・範囲は通らない ---
    def test_map_creation_and_save_only(self):
        ck = self.cookie("ADMIN_ACCOUNT", POWER_PW)
        for path in roles.POWER_PERSISTENT_EXCEPTION_APIS:
            code, _d = self.post(path, {"name": "festival_new"}, ck)
            self.assertEqual(code, 200, path)
        for path in ("/api/pins/add", "/api/pins/update", "/api/pins/delete", "/api/map_view/set", "/api/map_view/estimate",
                     "/api/map_view/save", "/api/boundary/set", "/api/boundary/clear", "/api/keepout_zones/add"):
            code, _d = self.post(path, {}, ck)
            self.assertEqual(code, 403, path)
        self.assertEqual(self.mapping.calls[0][:2], ("save_map", ("festival_new",)))

    # --- (e) 他のアカウントの動作は変わらない ---
    def test_other_accounts_unchanged(self):
        op = self.cookie("kari-op", t.OP_PASSWORD)
        for path, body, want in (
            ("/api/speed_settings", {"manual_linear_mps": 0.3}, 403), ("/api/mapping/start", {}, 403),
            ("/api/mapping/save", {"name": "x"}, 403), ("/api/pid_gains", {}, 403), ("/api/exploration/start", {}, 403),
            ("/api/arm/command", {"cmd": "goto", "deg": 1}, 403), ("/api/mapping/load", {"name": "x"}, 200),
            ("/api/soft_estop", {"engaged": True}, 200),
        ):
            self.assertEqual(self.post(path, body, op)[0], want, ("operator", path))
        tl = self.cookie("TL", "tl-pass")
        for path, body in (("/api/mapping/save", {"name": "x"}), ("/api/arm/command", {"cmd": "save"}),
                           ("/api/motion_actions", {"arm_swing_straight": True}), ("/api/pins/add", {"x": 1, "y": 2})):
            self.assertNotEqual(self.post(path, body, tl)[0], 403, ("admin", path))
        code, d, _ = http("POST", self.base + "/api/login", {"username": "guest", "password": ""})
        gk = _.split(";")[0]
        for path in ("/api/speed_settings", "/api/mapping/start"):
            self.assertEqual(self.post(path, {}, gk)[0], 403, ("guest", path))

    def test_whoami_for_power(self):
        ck = self.cookie("ADMIN_ACCOUNT", POWER_PW)
        code, d, _ = http("GET", self.base + "/api/whoami", None, ck)
        self.assertEqual(d["role"], "power_operator")
        self.assertTrue(d["default_allow"])
        self.assertIn("robot.speed", d["permissions"])
        self.assertNotIn("map.pins_edit", d["permissions"])
        self.assertIn("map.pins_edit", d["admin_only"])
        self.assertEqual(d["persistent_apis"], list(roles.POWER_PERSISTENT_EXCEPTION_APIS))
        self.assertIn("ephemeral_count", d)
        # TL・operatorのwhoamiの形は変わらない
        tl = self.cookie("TL", "tl-pass")
        d2 = http("GET", self.base + "/api/whoami", None, tl)[1]
        self.assertEqual(d2["role"], "admin")
        self.assertNotIn("default_allow", d2)
        op = self.cookie("kari-op", t.OP_PASSWORD)
        d3 = http("GET", self.base + "/api/whoami", None, op)[1]
        self.assertEqual(d3["role"], "operator")
        self.assertNotIn("default_allow", d3)

    def test_accounts_api_is_admin_only(self):
        ck = self.cookie("ADMIN_ACCOUNT", POWER_PW)
        self.assertEqual(http("GET", self.base + "/api/accounts", None, ck)[0], 403)
        tl = self.cookie("TL", "tl-pass")
        code, d, _ = http("GET", self.base + "/api/accounts", None, tl)
        self.assertEqual(code, 200)
        text = json.dumps(d)
        self.assertNotIn(POWER_HASH, text)
        row = [a for a in d["accounts"] if a["username"] == "ADMIN_ACCOUNT"][0]
        self.assertEqual(row["role"], "power_operator")


if __name__ == "__main__":
    unittest.main(verbosity=1)
