"""管理画面(PC版)の「iPad対話」カードのテスト(2026-12-01追加。test_head_panel.py / test_bgm_proxy.py の流儀)。

2台目の talk_server は、テストの中で標準ライブラリの http.server で立てる偽物(実機・ネットワーク・音声には触れない)。
- TalkProxy: 状態の取得(正常・旧版で404・応答なし・遅い・壊れた応答・大きすぎる応答・型違い)、停止・テスト発話・受付の切り替え、
  未設定、許可リスト以外が転送されないこと(経路・本文)
- 実サーバー(make_dashboard_handler)のAPI: GET /api/talk/state、POST /api/talk/command
  権限(未ログイン401、guest 403、operatorは talk.control が無いと403・stopは通る、付与後は通る、adminは通る)、
  緊急停止中は say_test と受付の再開が409(stop・受付の停止は通る)、入力検証は400で何も転送しない
- roles: talk.stop は SAFE(operator・restrictedも持つ)、talk.control は付与可能
- 画面: カードとボタンのid、権限の目印、JS構文、利用者向けの文言にIPや「ラズパイ」が無い

実行: python -m unittest discover -s test -p "test_talk_panel.py"
"""
import json
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import test_account_roles_http as T  # noqa: E402
import test_dashboard_layout as L  # noqa: E402

from nokosahen_core import dashboard_common as dc  # noqa: E402
from nokosahen_core import roles  # noqa: E402
from nokosahen_core import talk_proxy as tp  # noqa: E402

NODE = shutil.which("node")

INFO = {"ok": True, "service": "talk_server", "accept": True, "model": "qwen2.5:7b", "bridge_ok": True, "ollama_ok": True,
        "menu": {"first": "2026-06-01", "last": "2026-06-30", "count": 22}}


class FakeTalk(BaseHTTPRequestHandler):
    """偽の talk_server。mode で挙動を変える。requests に (method, path, body) を残す。"""
    mode = "normal"
    accept = True
    requests = []

    def log_message(self, *a):
        pass

    def _reply(self, code, body, raw=None):
        data = raw if raw is not None else json.dumps(body, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _body(self):
        n = int(self.headers.get("Content-Length", "0"))
        return json.loads(self.rfile.read(n).decode()) if n else None

    def do_GET(self):
        FakeTalk.requests.append(("GET", self.path, None))
        m = FakeTalk.mode
        if m == "slow":
            time.sleep(1.5)
        if m == "broken":
            return self._reply(200, None, raw=b"<html>not json</html>")
        if m == "huge":
            return self._reply(200, None, raw=b'{"ok":true,"model":"' + b"x" * (tp.MAX_BODY + 10) + b'"}')
        if m == "error":
            return self._reply(500, {"error": "boom"})
        if m == "garbage":
            return self._reply(200, {"accept": "yes", "model": 12, "bridge_ok": "true", "ollama_ok": None,
                                     "menu": {"first": "x", "last": "2026-01-01", "count": -1}})
        if m == "list":
            return self._reply(200, [1, 2])
        if self.path == "/api/info":
            if m == "legacy":
                return self._reply(404, {"error": "not found"})
            return self._reply(200, dict(INFO, accept=FakeTalk.accept, model="m" * 200 if m == "longmodel" else "qwen2.5:7b"))
        if self.path == "/api/status":
            return self._reply(200, {"ok": True})
        return self._reply(404, {"error": "not found"})

    def do_POST(self):
        body = self._body()
        FakeTalk.requests.append(("POST", self.path, body))
        m = FakeTalk.mode
        if m == "slow":
            time.sleep(1.5)
        if m == "broken":
            return self._reply(200, None, raw=b"oops")
        if m == "huge":
            return self._reply(200, None, raw=b'{"ok":true,"pad":"' + b"x" * (tp.MAX_BODY + 10) + b'"}')
        if m == "error":
            return self._reply(500, {"error": "boom"})
        if m == "list":
            return self._reply(200, [1])
        if m == "legacy" and self.path == "/api/accept":
            return self._reply(404, {"error": "not found"})
        if self.path == "/api/accept":
            FakeTalk.accept = body["enabled"]
            return self._reply(200, {"ok": True, "accept": FakeTalk.accept})
        if self.path in ("/api/say",) and not FakeTalk.accept:
            return self._reply(503, {"ok": False, "error": "accept_disabled"})
        if self.path in ("/api/stop", "/api/say"):
            return self._reply(200, {"ok": True})
        return self._reply(404, {"error": "not found"})


def serve_fake():
    srv = ThreadingHTTPServer(("127.0.0.1", 0), FakeTalk)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv, f"http://127.0.0.1:{srv.server_address[1]}"


class FakeBase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fake, cls.url = serve_fake()

    @classmethod
    def tearDownClass(cls):
        cls.fake.shutdown()
        cls.fake.server_close()

    def setUp(self):
        FakeTalk.mode = "normal"
        FakeTalk.accept = True
        FakeTalk.requests = []


class ProxyTest(FakeBase):
    def proxy(self, **kw):
        return tp.TalkProxy(self.url, timeout_s=kw.pop("timeout_s", 0.5), **kw)

    def test_unconfigured(self):
        for raw in ("", "   ", None, "ftp://x", "file:///etc/passwd", "javascript:alert(1)", "http://", "not a url", "http://h/?q=1", 5):
            p = tp.TalkProxy(raw)
            self.assertFalse(p.configured, raw)
            d = p.get_state()
            self.assertEqual((d["configured"], d["reachable"], d["state"], d["links"]), (False, False, None, []), raw)
            self.assertFalse(p.stop()["ok"])
            self.assertFalse(p.say_test()["ok"])
            self.assertFalse(p.set_accept(True)[1]["ok"])
        self.assertEqual(FakeTalk.requests, [])

    def test_state_normal(self):
        d = self.proxy(clock=lambda: 1234.5).get_state()
        self.assertEqual((d["ok"], d["configured"], d["reachable"]), (True, True, True))
        self.assertEqual(d["state"], {"accept": True, "model": "qwen2.5:7b", "bridge_ok": True, "ollama_ok": True,
                                      "menu": {"first": "2026-06-01", "last": "2026-06-30", "count": 22}})
        self.assertEqual(d["checked_at"], 1234.5)
        self.assertEqual(FakeTalk.requests, [("GET", "/api/info", None)])

    def test_links_from_settings_not_hardcoded(self):
        p = self.proxy()
        self.assertEqual([l["url"] for l in p.get_state()["links"]], [self.url + "/start", self.url + "/mood", self.url + "/"])
        p2 = self.proxy(public_url="https://example.invalid/talk/")
        self.assertEqual([l["url"] for l in p2.get_state()["links"]],
                         ["https://example.invalid/talk/start", "https://example.invalid/talk/mood", "https://example.invalid/talk/"])
        # 公開URLが不正なら基準のURLを使う
        self.assertEqual(self.proxy(public_url="javascript:x").links()[0]["url"], self.url + "/start")

    def test_legacy_server_without_info(self):
        FakeTalk.mode = "legacy"
        d = self.proxy().get_state()
        self.assertEqual((d["reachable"], d["legacy"]), (True, True))
        self.assertEqual(d["state"], {"accept": None, "model": None, "bridge_ok": True, "ollama_ok": None, "menu": None})
        self.assertEqual([r[1] for r in FakeTalk.requests], ["/api/info", "/api/status"])
        code, d = self.proxy().set_accept(False)
        self.assertFalse(d["ok"])
        self.assertIn("未対応", d["message"])

    def test_no_response(self):
        s, port = serve_fake()
        s.shutdown()
        s.server_close()
        p = tp.TalkProxy(f"http://127.0.0.1:{port}", timeout_s=0.5)
        d = p.get_state()
        self.assertEqual((d["ok"], d["configured"], d["reachable"], d["state"]), (True, True, False, None))
        for r in (p.stop(), p.say_test(), p.set_accept(True)[1]):
            self.assertEqual((r["ok"], r["reachable"]), (False, False))
            self.assertIn("応答がありません", r["message"])

    def test_slow_server_times_out_quickly(self):
        FakeTalk.mode = "slow"
        t0 = time.monotonic()
        d = self.proxy(timeout_s=0.3).get_state()
        self.assertLess(time.monotonic() - t0, 1.2)
        self.assertFalse(d["reachable"])
        t0 = time.monotonic()
        self.assertFalse(self.proxy(timeout_s=0.3).stop()["ok"])
        self.assertLess(time.monotonic() - t0, 1.2)

    def test_broken_responses_are_no_response_not_exceptions(self):
        for mode in ("broken", "huge", "error", "list"):
            FakeTalk.mode = mode
            d = self.proxy().get_state()
            self.assertEqual((d["ok"], d["reachable"], d["state"]), (True, False, None), mode)
            self.assertFalse(self.proxy().stop()["ok"], mode)

    def test_garbage_fields_are_dropped_by_validation(self):
        FakeTalk.mode = "garbage"
        d = self.proxy().get_state()
        self.assertTrue(d["reachable"])
        self.assertEqual(d["state"], {"accept": None, "model": None, "bridge_ok": None, "ollama_ok": None, "menu": None})

    def test_long_strings_are_truncated(self):
        FakeTalk.mode = "longmodel"
        self.assertEqual(len(self.proxy().get_state()["state"]["model"]), tp.MAX_STR)

    def test_validate_info_direct(self):
        v = tp.validate_info
        self.assertEqual(v(None)["accept"], None)
        self.assertEqual(v({"menu": {"first": "2026-06-01", "last": "2026-06-30", "count": True}})["menu"], None)
        self.assertEqual(v({"menu": {"first": "2026-06-01 ", "last": "2026-06-30", "count": 3}})["menu"], None)
        self.assertEqual(v({"accept": False})["accept"], False)
        self.assertNotIn("secret", json.dumps(v({"secret": "x", "ollama_url": "http://h", "model": "m"})))

    def test_stop_say_accept_send_fixed_bodies(self):
        p = self.proxy()
        self.assertEqual(p.stop()["ok"], True)
        self.assertEqual(p.say_test()["ok"], True)
        code, r = p.set_accept(False)
        self.assertEqual((code, r["ok"], r["accept"]), (200, True, False))
        code, r = p.set_accept(True)
        self.assertEqual((code, r["accept"]), (200, True))
        self.assertEqual(FakeTalk.requests, [
            ("POST", "/api/stop", {}),
            ("POST", "/api/say", {"text": tp.TEST_TEXT}),
            ("POST", "/api/accept", {"enabled": False}),
            ("POST", "/api/accept", {"enabled": True}),
        ])
        self.assertLessEqual(len(tp.TEST_TEXT), 80)

    def test_say_while_accept_disabled_reports_clear_message(self):
        p = self.proxy()
        p.set_accept(False)
        r = p.say_test()
        self.assertEqual((r["ok"], r["status"]), (False, 503))
        self.assertIn("受付を停止中", r["message"])

    def test_set_accept_rejects_non_bool_without_sending(self):
        p = self.proxy()
        for bad in (None, "true", 1, 0, [], {}):
            code, r = p.set_accept(bad)
            self.assertEqual((code, r["ok"]), (400, False), bad)
        self.assertEqual(FakeTalk.requests, [])

    def test_only_allowlisted_requests_ever_leave(self):
        p = self.proxy()
        p.get_state(); p.stop(); p.say_test(); p.set_accept(True)
        allowed = {("GET", "/api/info"), ("POST", "/api/stop"), ("POST", "/api/say"), ("POST", "/api/accept")}
        self.assertTrue({(m, path) for m, path, _ in FakeTalk.requests} <= allowed)
        self.assertEqual(tp.COMMANDS, ("stop", "say_test", "accept"))
        # プロキシは任意のパス・本文を受け取る公開メソッドを持たない
        public = {n for n in dir(p) if not n.startswith("_") and callable(getattr(p, n))}
        self.assertEqual(public, {"get_state", "stop", "say_test", "set_accept", "links"})


class ApiBase(FakeBase, T.Base):
    # T.Base.setUpClass/tearDownClass(他の偽サーバー)も呼ぶ
    @classmethod
    def setUpClass(cls):
        T.Base.setUpClass.__func__(cls)
        cls.fake, cls.url = serve_fake()

    @classmethod
    def tearDownClass(cls):
        cls.fake.shutdown()
        cls.fake.server_close()
        T.Base.tearDownClass.__func__(cls)

    def setUp(self):
        FakeTalk.mode = "normal"
        FakeTalk.accept = True
        FakeTalk.requests = []

    def start_talk(self, perms=None, with_talk=True, url=None, timeout_s=0.5):
        self.teleop = T.FakeTeleop()
        self.store = self.make_store(True, perms)
        self.talk = tp.TalkProxy(self.url if url is None else url, timeout_s=timeout_s) if with_talk else None
        handler = dc.make_dashboard_handler(
            lambda: b"<html></html>", lambda: {}, self.teleop, talk=self.talk,
            auth_username="TL", auth_password="tl-pass", enforce_single_controller=False, account_store=self.store,
            ephemeral=T.eo.EphemeralOverrides(None))
        self.srv, self.port = T.serve(handler)
        self.base = f"http://127.0.0.1:{self.port}"
        self.addCleanup(self._stop)
        self.admin = self.cookie("TL", "tl-pass")
        self.op = self.cookie("kari-op", T.OP_PASSWORD)
        self.guest = self.cookie("guest", "")

    def posts(self):
        return [r for r in FakeTalk.requests if r[0] == "POST"]


class ApiTest(ApiBase):
    def test_state_requires_login_and_guest_can_read(self):
        self.start_talk()
        self.assertEqual(self.call("GET", "/api/talk/state")[0], 401)
        for ck in (self.guest, self.op, self.admin):
            code, d = self.call("GET", "/api/talk/state", ck=ck)
            self.assertEqual(code, 200)
            self.assertTrue(d["configured"] and d["reachable"])
            self.assertEqual(d["state"]["model"], "qwen2.5:7b")
            self.assertEqual(d["state"]["menu"]["count"], 22)
            self.assertEqual(len(d["links"]), 3)
        self.assertEqual(self.posts(), [])

    def test_state_when_no_response_and_when_unconfigured(self):
        s, port = serve_fake()
        s.shutdown(); s.server_close()
        self.start_talk(url=f"http://127.0.0.1:{port}")
        code, d = self.call("GET", "/api/talk/state", ck=self.guest)
        self.assertEqual((code, d["configured"], d["reachable"]), (200, True, False))
        self.start_talk(url="")
        code, d = self.call("GET", "/api/talk/state", ck=self.guest)
        self.assertEqual((code, d["configured"], d["reachable"], d["links"]), (200, False, False, []))
        self.start_talk(with_talk=False)
        code, d = self.call("GET", "/api/talk/state", ck=self.guest)
        self.assertEqual((code, d["configured"]), (200, False))

    def test_slow_talk_server_does_not_freeze_dashboard(self):
        self.start_talk(timeout_s=0.3)
        FakeTalk.mode = "slow"
        t0 = time.monotonic()
        code, d = self.call("GET", "/api/talk/state", ck=self.admin)
        self.assertEqual((code, d["reachable"]), (200, False))
        self.assertLess(time.monotonic() - t0, 1.2)
        # 管理画面の他の経路は固まらない
        t0 = time.monotonic()
        self.assertEqual(self.call("GET", "/api/whoami", ck=self.admin)[0], 200)
        self.assertLess(time.monotonic() - t0, 1.0)

    def test_admin_commands(self):
        self.start_talk()
        self.assertEqual(self.call("POST", "/api/talk/command", {"cmd": "stop"}, self.admin)[1]["ok"], True)
        r = self.call("POST", "/api/talk/command", {"cmd": "say_test"}, self.admin)[1]
        self.assertEqual((r["ok"], r["message"]), (True, "テスト発話を送りました"))
        r = self.call("POST", "/api/talk/command", {"cmd": "accept", "enabled": False}, self.admin)[1]
        self.assertEqual((r["ok"], r["accept"]), (True, False))
        self.assertFalse(FakeTalk.accept)
        r = self.call("POST", "/api/talk/command", {"cmd": "say_test"}, self.admin)[1]
        self.assertFalse(r["ok"])
        self.assertIn("受付を停止中", r["message"])
        self.call("POST", "/api/talk/command", {"cmd": "accept", "enabled": True}, self.admin)
        self.assertTrue(FakeTalk.accept)
        self.assertEqual([(p, b) for _, p, b in self.posts()], [
            ("/api/stop", {}), ("/api/say", {"text": tp.TEST_TEXT}), ("/api/accept", {"enabled": False}),
            ("/api/say", {"text": tp.TEST_TEXT}), ("/api/accept", {"enabled": True})])

    def test_invalid_is_400_and_forwards_nothing(self):
        self.start_talk()
        bad = [{}, {"cmd": "nope"}, {"cmd": 3}, {"cmd": "accept"}, {"cmd": "accept", "enabled": "true"}, {"cmd": "accept", "enabled": 1},
               {"cmd": "say"}, {"cmd": "status"}, {"cmd": "../api/say"}]
        for body in bad:
            code, d = self.call("POST", "/api/talk/command", body, self.admin)
            self.assertEqual((code, d["error"]), (400, "bad_request"), body)
        self.assertEqual(FakeTalk.requests, [])

    def test_extra_fields_cannot_choose_path_or_text(self):
        self.start_talk()
        self.call("POST", "/api/talk/command", {"cmd": "say_test", "text": "好きな文", "path": "/api/scenario", "url": "http://evil/"}, self.admin)
        self.call("POST", "/api/talk/command", {"cmd": "stop", "path": "/api/say", "text": "x"}, self.admin)
        self.assertEqual([(p, b) for _, p, b in FakeTalk.requests], [("/api/say", {"text": tp.TEST_TEXT}), ("/api/stop", {})])

    def test_guest_is_forbidden_even_for_stop(self):
        self.start_talk()
        for body in ({"cmd": "stop"}, {"cmd": "say_test"}, {"cmd": "accept", "enabled": False}):
            code, d = self.call("POST", "/api/talk/command", body, self.guest)
            self.assertEqual((code, d["error"]), (403, "guest_read_only"), body)
        self.assertEqual(self.call("POST", "/api/talk/command", {"cmd": "stop"})[0], 401)
        self.assertEqual(FakeTalk.requests, [])

    def test_operator_has_talk_control_by_default(self):
        # 2026-12-01 ユーザー指示: talk.control は operator が既定で持つ(付与しなくても、テスト発話・受付の切り替えができる)
        self.start_talk()
        for body in ({"cmd": "stop"}, {"cmd": "say_test"}, {"cmd": "accept", "enabled": False}, {"cmd": "accept", "enabled": True}):
            self.assertEqual(self.call("POST", "/api/talk/command", body, self.op)[0], 200, body)
        self.assertEqual(len(self.posts()), 4)

    def test_operator_with_grant_passes(self):
        self.start_talk(perms=["talk.control"])
        for body in ({"cmd": "say_test"}, {"cmd": "accept", "enabled": False}, {"cmd": "accept", "enabled": True}, {"cmd": "stop"}):
            self.assertEqual(self.call("POST", "/api/talk/command", body, self.op)[0], 200, body)
        self.assertEqual(len(self.posts()), 4)

    def test_estop_blocks_speaking_but_not_stopping(self):
        self.start_talk()
        self.teleop.soft_estop_engaged = True
        for body in ({"cmd": "say_test"}, {"cmd": "accept", "enabled": True}):
            code, d = self.call("POST", "/api/talk/command", body, self.admin)
            self.assertEqual((code, d["error"]), (409, "estop_engaged"), body)
        self.assertEqual(FakeTalk.requests, [])
        for ck in (self.admin, self.op):
            self.assertEqual(self.call("POST", "/api/talk/command", {"cmd": "stop"}, ck)[1]["ok"], True)
        r = self.call("POST", "/api/talk/command", {"cmd": "accept", "enabled": False}, self.admin)[1]
        self.assertTrue(r["ok"])
        self.assertEqual([p for _, p, _ in self.posts()], ["/api/stop", "/api/stop", "/api/accept"])
        # 状態の閲覧は緊急停止中でも通る
        self.assertEqual(self.call("GET", "/api/talk/state", ck=self.guest)[0], 200)

    def test_no_response_on_command_is_reported_not_raised(self):
        s, port = serve_fake()
        s.shutdown(); s.server_close()
        self.start_talk(url=f"http://127.0.0.1:{port}")
        for body in ({"cmd": "stop"}, {"cmd": "say_test"}, {"cmd": "accept", "enabled": False}):
            code, d = self.call("POST", "/api/talk/command", body, self.admin)
            self.assertEqual((code, d["ok"], d["reachable"]), (200, False, False), body)

    def test_unconfigured_command(self):
        self.start_talk(url="")
        code, d = self.call("POST", "/api/talk/command", {"cmd": "stop"}, self.admin)
        self.assertEqual((code, d["ok"], d["configured"]), (200, False, False))

    def test_not_available_without_talk(self):
        self.start_talk(with_talk=False)
        self.assertEqual(self.call("POST", "/api/talk/command", {"cmd": "stop"}, self.admin)[0], 404)

    def test_other_talk_paths_are_not_routes(self):
        self.start_talk()
        for path in ("/api/talk", "/api/talk/say", "/api/talk/proxy", "/api/talk/state/x"):
            self.assertIn(self.call("POST", path, {"text": "x"}, self.admin)[0], (400, 403, 404), path)
            self.assertIn(self.call("GET", path, ck=self.admin)[0], (400, 403, 404), path)
        self.assertEqual(FakeTalk.requests, [])


class RolesTest(unittest.TestCase):
    def test_tiers(self):
        self.assertEqual(roles.CAPABILITIES["talk.control"].tier, roles.TIER_ROLE_DEFAULT)
        self.assertEqual(roles.CAPABILITIES["talk.stop"].tier, roles.TIER_SAFE)
        self.assertIn("talk.stop", roles.role_caps(roles.ROLE_OPERATOR))
        self.assertIn("talk.stop", roles.role_caps(roles.ROLE_RESTRICTED))
        self.assertNotIn("talk.stop", roles.role_caps(roles.ROLE_VIEWER))
        self.assertIn("talk.control", roles.role_caps(roles.ROLE_OPERATOR))          # operator は既定で持つ(2026-12-01)
        self.assertNotIn("talk.control", roles.role_caps(roles.ROLE_RESTRICTED))
        self.assertNotIn("talk.control", roles.role_caps(roles.ROLE_VIEWER))
        self.assertIn("talk.control", roles.role_caps(roles.ROLE_ADMIN))
        self.assertEqual(roles.CAPABILITIES["talk.control"].recommend, "-")

    def test_rule(self):
        self.assertEqual(roles.required_capabilities("POST", "/api/talk/command", {"cmd": "stop"}), ["talk.stop"])
        for c in ("say_test", "accept", "x", None, 3):
            self.assertEqual(roles.required_capabilities("POST", "/api/talk/command", {"cmd": c}), ["talk.control"])
        self.assertEqual(roles.required_capabilities("POST", "/api/talk/command", {}), ["talk.control"])
        self.assertEqual(roles.required_capabilities("POST", "/api/talk/command", None), ["talk.control"])
        # 既存の規則は変わらない
        self.assertEqual(roles.required_capabilities("POST", "/api/head/command", {"cmd": "stop"}), ["head.stop"])
        roles.validate_tables()

    def test_labels_are_japanese(self):
        for n in ("talk.control", "talk.stop"):
            self.assertRegex(roles.CAPABILITIES[n].label, r"[ぁ-ん]")


PAGES = L.pages()
PC = PAGES["HTML"]
PC_MARKUP, PC_JS, PC_SCRIPTS = L.split(PC)

IDS = ["talkCard", "talkBadge", "talkRun", "talkAccept", "talkBridge", "talkOllama", "talkModel", "talkMenu", "talkChecked",
       "talkStopBtn", "talkCtl", "talkTestBtn", "talkAcceptBtn", "talkLinks", "talkHint"]


class PageTest(unittest.TestCase):
    def card(self):
        return PC_MARKUP[PC_MARKUP.index('id="grpTalk"'):PC_MARKUP.index('id="grpRules"')]

    def test_card_and_buttons_exist_once(self):
        for i in IDS:
            self.assertEqual(len(re.findall(r'id="%s"' % i, PC_MARKUP)), 1, i)

    def test_card_is_in_settings_tab_and_toc(self):
        self.assertGreater(PC_MARKUP.index('id="talkCard"'), PC_MARKUP.index('id="tab-settings"'))
        self.assertIn('href="#grpTalk"', PC_MARKUP)

    def test_capability_marks(self):
        self.assertRegex(PC_MARKUP, r'data-cap="talk\.stop"[^>]*>\s*<button id="talkStopBtn"')
        ctl_at = PC_MARKUP.index('id="talkCtl"')
        self.assertIn('data-cap="talk.control"', PC_MARKUP[ctl_at - 40:ctl_at + 20])
        ctl = PC_MARKUP[ctl_at:PC_MARKUP.index('id="talkLinks"')]
        for i in ("talkTestBtn", "talkAcceptBtn"):
            self.assertIn('id="%s"' % i, ctl)
        self.assertNotIn("talkStopBtn", ctl)   # 止めるは talk.control の外(権限が別)

    def test_texts(self):
        for t in ("しゃべっている内容を止める", "テスト発話", "受付を停止する", "受付", "最終確認", "モデル", "メニューの日付"):
            self.assertIn(t, self.card())

    def test_js_behaviour_markers(self):
        for needle in ("/api/talk/state", "/api/talk/command", "NKField.poll(fetchTalk, 3000)", 'cmd: "stop"', 'cmd: "say_test"',
                       'cmd: "accept"', "ロボットのスピーカーから", "未設定", "応答なし", "navigator.clipboard", "l.url"):
            self.assertIn(needle, PC_JS, needle)
        # テスト発話は確認ダイアログつき。止めるは確認なし
        self.assertRegex(PC_JS, r'act\(\{ cmd: "say_test" \}, "[^"]+", TEST_CONFIRM_MSG\)')
        self.assertNotRegex(PC_JS, r'post\(\{ cmd: "stop" \}\)[^\n]*confirm')
        # サーバーから来た文字は textContent / value だけで入れる(innerHTMLにしない)
        js = PC_JS[PC_JS.index("iPad対話カード"):PC_JS.index("腕ふり・呼びかけ時の頭の動きの設定。状態は")]
        self.assertNotIn("innerHTML", js)

    def test_no_ip_or_raspi_wording_and_no_emoji(self):
        card = self.card()
        for w in ("ラズパイ", "ラズベリー", "Raspberry", "raspi", "Raspi"):
            self.assertNotIn(w, card, w)
        self.assertNotRegex(card, r"\d{1,3}\.\d{1,3}\.\d{1,3}\.\d{1,3}")
        self.assertNotRegex(card, "[!!\U0001F300-\U0001FAFF☀-➿]")
        self.assertNotRegex(card, r"font-weight:\s*[7-9]00|font-weight:\s*bold")

    def test_node_params_default_empty(self):
        src = (Path(dc.__file__).parent / "full_dashboard_node.py").read_text(encoding="utf-8")
        self.assertIn('self.declare_parameter("talk_server_url", "")', src)
        self.assertIn('self.declare_parameter("talk_public_url", "")', src)
        self.assertIn("talk=self.talk,", src)

    def test_no_hardcoded_ip_in_new_code(self):
        for mod in ("talk_proxy.py",):
            text = (Path(dc.__file__).parent / mod).read_text(encoding="utf-8")
            self.assertNotRegex(text, r"\b\d{1,3}\.\d{1,3}\.\d{1,3}\.\d{1,3}\b", mod)

    @unittest.skipIf(NODE is None, "node not installed")
    def test_scripts_pass_node_check(self):
        for i, body in enumerate(PC_SCRIPTS):
            with tempfile.NamedTemporaryFile("w", suffix=".js", delete=False, encoding="utf-8") as f:
                f.write(body)
            r = subprocess.run([NODE, "--check", f.name], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, f"script#{i}: {r.stderr}")


if __name__ == "__main__":
    unittest.main()
