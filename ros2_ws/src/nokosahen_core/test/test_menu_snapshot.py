"""GET /api/menu_snapshot(メニュー名・残数の読み取り専用スナップショット。2026-12-06、docs/ipad_talk_menu_sync.md)のテスト。

ROS・ロボット・2台目には一切触れない(ROSが無ければスタブ、HTTPは127.0.0.1の空きポートの本物のハンドラ)。確認すること:
- 内容: 名前・初期食数・残数・売り切れ・source。残数が分からない項目は null(0にしない)。メニュー編集で名前が変わると反映される
- アクセス制限: 許可IP(menu_snapshot_allow_ips)か、ログイン済み(管理画面・iPad表示)だけ。それ以外は403。書き込み(POST)は405
- 応答: 小さい(数KB以内)・キャッシュしない・秘密を含まない
実行: python -m unittest discover -s ros2_ws/src/nokosahen_core/test -p "test_menu_snapshot.py"
"""
import json
import sys
import threading
import time
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_ipad_display as tid  # noqa: E402  (ROSスタブの設定・共通の部品)

dc, dh, dr = tid.dc, tid.dh, tid.dr
http, jhttp = tid.http, tid.jhttp


def state(items, stamp=None):
    return {"stamp": time.time() if stamp is None else stamp, "items": items}


ITEMS = [
    {"name": "Aランチ", "initial": 100, "remaining": 60, "sold": 40},
    {"name": "Bランチ", "initial": 80, "remaining": 0, "sold": 80},
]


class BuildSnapshotTest(unittest.TestCase):
    def test_contents(self):
        now = 2_000_000_000.0
        s = dr.build_menu_snapshot(state(ITEMS, now - 5), now=now)
        self.assertEqual(s["ok"], True)
        self.assertEqual(s["age_s"], 5.0)
        self.assertRegex(s["updated_at"], r"^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d[+-]\d\d:\d\d$")
        a, b = s["items"]
        self.assertEqual((a["key"], a["name"], a["initial"], a["remaining"], a["sold_out"], a["source"]),
                         ("Aランチ", "Aランチ", 100, 60, False, "unknown"))
        self.assertEqual((b["remaining"], b["sold_out"]), (0, True))
        self.assertEqual(set(a), {"key", "name", "initial", "remaining", "sold_out", "source"})

    def test_unknown_remaining_is_null_not_zero(self):
        s = dr.build_menu_snapshot(state([{"name": "X", "initial": 10}, {"name": "Y", "initial": 10, "remaining": "5"},
                                          {"name": "Z", "initial": True, "remaining": -1}]))
        for it in s["items"]:
            self.assertIsNone(it["remaining"], it)
            self.assertIsNone(it["sold_out"], it)
        self.assertEqual([it["initial"] for it in s["items"]], [10, 10, None])

    def test_no_state_and_bad_stamp(self):
        for ms in (None, {}, {"items": "x"}, []):
            s = dr.build_menu_snapshot(ms)
            self.assertEqual((s["ok"], s["items"], s["updated_at"], s["age_s"]), (True, [], None, None), ms)
        for stamp in (None, 12.5, "x", True):
            s = dr.build_menu_snapshot({"stamp": stamp, "items": ITEMS})
            self.assertEqual((s["updated_at"], s["age_s"]), (None, None), stamp)

    def test_limits(self):
        many = [{"name": f"M{i}", "initial": 1, "remaining": 1} for i in range(30)] + [{"name": "  "}, "x", {"name": 5}]
        s = dr.build_menu_snapshot(state(many))
        self.assertEqual(len(s["items"]), 12)
        long = dr.build_menu_snapshot(state([{"name": "あ" * 100, "initial": 1, "remaining": 1}]))
        self.assertEqual(len(long["items"][0]["name"]), 40)

    def test_allow_ip_parsing(self):
        self.assertEqual(dr.parse_allow_ips("198.51.100.3, 127.0.0.1"), {"198.51.100.3", "127.0.0.1"})
        self.assertEqual(dr.parse_allow_ips(["a", " b "]), {"a", "b"})
        self.assertEqual(dr.parse_allow_ips(None), frozenset())
        self.assertTrue(dr.snapshot_ip_allowed("198.51.100.3", "198.51.100.3,127.0.0.1"))
        self.assertTrue(dr.snapshot_ip_allowed("::ffff:198.51.100.3", "198.51.100.3"))
        self.assertFalse(dr.snapshot_ip_allowed("198.51.100.4", "198.51.100.3,127.0.0.1"))
        self.assertFalse(dr.snapshot_ip_allowed("127.0.0.1", ""))       # 一覧が空なら、ループバックも許さない(ログインが要る)
        self.assertFalse(dr.snapshot_ip_allowed("198.51.100.30", "198.51.100.3"))   # 前方一致にしない


class DirectHandlerTest(unittest.TestCase):
    """外部IPからの接続は 127.0.0.1 のテストサーバでは作れないので、偽のハンドラを直接渡す。"""

    def setUp(self):
        self.hub, _, _ = tid.new_hub("snap_direct", menu_state_provider=lambda: state(ITEMS))

    def call(self, ip, logged_in=False, allow="198.51.100.3,127.0.0.1"):
        hd = tid.FakeHandler(ip)
        dr.handle_menu_snapshot_get(hd, self.hub, allow, lambda: logged_in)
        return hd

    def test_allowed_ip_gets_it(self):
        for ip in ("198.51.100.3", "127.0.0.1"):
            hd = self.call(ip)
            self.assertEqual(hd.status, 200, ip)
            self.assertEqual([i["name"] for i in hd.json["items"]], ["Aランチ", "Bランチ"])
            self.assertEqual(hd.sent["Cache-Control"], "no-store")
            self.assertLess(len(hd.wfile.getvalue()), 4096)

    def test_other_ip_is_403_unless_logged_in(self):
        for ip in ("198.51.100.4", "203.0.113.20", "192.0.2.9", "::1"):
            hd = self.call(ip)
            self.assertEqual((hd.status, hd.json), (403, {"ok": False, "error": "forbidden"}), ip)
            self.assertNotIn("items", hd.wfile.getvalue().decode())
            self.assertEqual(self.call(ip, logged_in=True).status, 200, ip)

    def test_login_check_failure_is_forbidden(self):
        hd = tid.FakeHandler("10.9.9.9")

        def boom():
            raise RuntimeError("x")

        dr.handle_menu_snapshot_get(hd, self.hub, "198.51.100.3", boom)
        self.assertEqual(hd.status, 403)

    def test_provider_failure_gives_empty_list(self):
        def boom():
            raise RuntimeError("x")

        hub, _, _ = tid.new_hub("snap_direct2", menu_state_provider=boom)
        hd = tid.FakeHandler("127.0.0.1")
        dr.handle_menu_snapshot_get(hd, hub, "127.0.0.1", lambda: False)
        self.assertEqual((hd.status, hd.json["items"]), (200, []))


class SnapshotHttpTest(unittest.TestCase):
    def start(self, allow="127.0.0.1", with_hub=True):
        name = "http_snap_" + self.id().split(".")[-1]
        self.ms = state([dict(i) for i in ITEMS])
        self.hub, _, _ = tid.new_hub(name, menu_state_provider=lambda: self.ms,
                                     inventory_sink=lambda topic, payload: True) if with_hub else (None, None, None)
        handler = dc.make_dashboard_handler(
            lambda: b"<html>dash</html>", lambda: {}, tid.FakeTeleop(), auth_username="TL", auth_password="tl-pass",
            enforce_single_controller=False, display_hub=self.hub, display_auth_username="ADMIN_ACCOUNT",
            display_auth_password=tid.DISPLAY_PW, menu_snapshot_allow_ips=allow)
        self.srv = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()
        self.base = f"http://127.0.0.1:{self.srv.server_address[1]}"
        self.url = self.base + "/api/menu_snapshot"
        self.addCleanup(lambda: (self.srv.shutdown(), self.srv.server_close()))

    def tl(self):
        code, d, h = jhttp("POST", self.base + "/api/login", {"username": "TL", "password": "tl-pass"})
        self.assertEqual(code, 200, d)
        return h.get("Set-Cookie", "").split(";")[0]

    def dl(self):
        code, d, h = jhttp("POST", self.base + "/display/api/login", {"username": "ADMIN_ACCOUNT", "password": tid.DISPLAY_PW})
        self.assertEqual(code, 200, d)
        return h.get("Set-Cookie", "").split(";")[0]

    def test_allowed_ip_reads_without_login(self):
        self.start("198.51.100.3,127.0.0.1")
        code, b, h = http("GET", self.url)
        d = json.loads(b)
        self.assertEqual(code, 200)
        self.assertEqual([(i["name"], i["remaining"], i["sold_out"]) for i in d["items"]], [("Aランチ", 60, False), ("Bランチ", 0, True)])
        self.assertEqual(h["Cache-Control"], "no-store")
        self.assertLess(len(b), 4096)

    def test_not_allowed_is_403_but_logged_in_can_read(self):
        self.start("198.51.100.3")          # テストの接続元 127.0.0.1 は許可外
        code, b, _ = http("GET", self.url)
        self.assertEqual(code, 403)
        self.assertNotIn("Aランチ", b.decode())
        self.assertEqual(http("GET", self.url, cookie="nokosahen_session=bad")[0], 403)
        self.assertEqual(http("GET", self.url, cookie=self.tl())[0], 200)      # 管理画面のログイン
        self.assertEqual(http("GET", self.url, cookie=self.dl())[0], 200)      # iPad表示のログイン

    def test_empty_allow_list_needs_login(self):
        self.start("")
        self.assertEqual(http("GET", self.url)[0], 403)
        self.assertEqual(http("GET", self.url, cookie=self.tl())[0], 200)

    def test_write_methods_are_refused(self):
        self.start("127.0.0.1")
        ck = self.tl()
        for cookie in (None, ck):
            code, b, h = http("POST", self.url, {"items": []}, cookie=cookie)
            self.assertEqual(code, 405, cookie)
            self.assertEqual(h["Allow"], "GET")
        for method in ("PUT", "DELETE", "PATCH"):
            self.assertGreaterEqual(http(method, self.url, {"x": 1}, cookie=ck)[0], 400, method)
        self.assertEqual(self.ms["items"], ITEMS)       # 状態は変わらない

    def test_menu_edit_rename_is_reflected(self):
        self.start("127.0.0.1")
        self.ms = state([{"name": "Aセット", "initial": 100, "remaining": 60, "sold": 40}, ITEMS[1]])
        d = json.loads(http("GET", self.url)[1])
        self.assertEqual([i["name"] for i in d["items"]], ["Aセット", "Bランチ"])
        self.ms = state([])
        self.assertEqual(json.loads(http("GET", self.url)[1])["items"], [])

    def test_not_configured_without_display_hub(self):
        self.start("127.0.0.1", with_hub=False)
        self.assertEqual(http("GET", self.url)[0], 404)

    def test_other_api_still_needs_login(self):
        self.start("127.0.0.1")       # 許可IPでも、ほかの管理画面APIは認証が要る(スナップショットだけが例外)
        self.assertEqual(http("GET", self.base + "/api/menu/state")[0], 401)


class TalkProxyMenuSyncTest(unittest.TestCase):
    """管理画面の中継(talk_proxy)は、2台目の menu_sync を型を確かめて通す。古い2台目(無い)ではキー自体を足さない。"""

    def test_passes_only_known_fields(self):
        from nokosahen_core import talk_proxy as tp
        base = {"accept": True, "model": "m", "bridge_ok": True, "ollama_ok": True, "menu": None}
        self.assertNotIn("menu_sync", tp.validate_info(base))
        v = tp.validate_info(dict(base, menu_sync={
            "enabled": True, "ok": True, "usable": True, "count": 3, "age_s": 2.5, "stale": False,
            "last_attempt_at": "2026-12-06T12:00:00+09:00", "last_success_at": "2026-12-06T12:00:00+09:00", "error": "", "secret": "x"}))
        ms = v["menu_sync"]
        self.assertEqual((ms["enabled"], ms["usable"], ms["count"], ms["age_s"], ms["stale"], ms["error"]), (True, True, 3, 2.5, False, ""))
        self.assertNotIn("secret", ms)
        bad = tp.validate_info(dict(base, menu_sync={"enabled": "yes", "count": -1, "age_s": True, "error": "<script>", "last_attempt_at": "x" * 99}))["menu_sync"]
        self.assertEqual((bad["enabled"], bad["count"], bad["age_s"], bad["error"], bad["last_attempt_at"]), (None, None, None, "", None))


if __name__ == "__main__":
    unittest.main()
