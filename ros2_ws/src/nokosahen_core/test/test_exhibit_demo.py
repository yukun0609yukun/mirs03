"""展示デモ(OCR画像だけの公開ページ /demo)のテスト(2026-12-01追加)。

- 既定は停止: 停止中は /demo の全パスが404、画像のAPIも404(OCRにも触れない)。起動したときだけ、ログインなしで200
- 起動中でも、見られるのは固定の4パスだけ(../・絶対パス・%エンコード・未知のパスは404)。管理画面・ほかのAPIにはログインなしで入れない
- 権限: ログインなし401 / guest 403 / operator は起動に demo.control が要る(付与後は可)・止めるだけ(demo.stop)は誰でも
- 自動停止(分)、再起動(新しいインスタンス)で停止に戻る、不正な入力は400
- 画像の置き場所: OCRの中継(既定)/ フォルダ(最新の1枚。シンボリックリンク・サブフォルダ・偽の拡張子は出さない)
- HTML: 外部URLなし、16:9でスクロールなし・はみ出さない構造、絵文字・「ラズパイ」なし。カードのHTML

実行: python -m unittest discover -s ros2_ws/src/nokosahen_core/test -p "test_exhibit_demo.py"
"""
import http.client
import json
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))

import test_account_roles_http as T  # noqa: E402
import test_dashboard_layout as L  # noqa: E402

from nokosahen_core import dashboard_common as dc  # noqa: E402
from nokosahen_core import exhibit_demo as ed  # noqa: E402
from nokosahen_core import roles  # noqa: E402

JPEG = b"\xff\xd8\xff\xe0" + b"fakejpeg-A" * 20
JPEG2 = b"\xff\xd8\xff\xe0" + b"fakejpeg-B" * 20
PNG = b"\x89PNG\r\n\x1a\n" + b"fakepng" * 20
NODE = shutil.which("node")


class FakeOcr:
    configured = True

    def __init__(self):
        self.images = {"preview": JPEG, "processed": JPEG2}
        self.calls = []

    def get_image(self, kind):
        self.calls.append(kind)
        data = self.images.get(kind)
        return (200, data) if data else (404, b"")

    def get_state(self):
        return {"ok": True, "state": {"readings": [
            {"slot": "A", "label": "Aランチ", "confirmed": 12, "seen": True},
            {"slot": "B", "label": "Bランチ", "confirmed": None, "seen": True},
            {"slot": "C", "label": "Cランチ", "confirmed": 3, "seen": False},
        ]}}


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def raw_get(port, path, headers=None):
    """パスをそのまま送る(urllibの正規化を通さない)。(status, headers, body)"""
    c = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    try:
        c.putrequest("GET", path, skip_host=False)
        for k, v in (headers or {}).items():
            c.putheader(k, v)
        c.endheaders()
        r = c.getresponse()
        return r.status, dict(r.getheaders()), r.read()
    finally:
        c.close()


class DemoBase(T.Base):
    def start_demo(self, perms=None, demo=None, ocr=None):
        T.Bridge.posts = []
        T.Pi.posts = []
        self.teleop = T.FakeTeleop()
        self.store = self.make_store(True, perms)
        self.clock = Clock()
        self.ocr = ocr or FakeOcr()
        self.demo = demo or ed.ExhibitDemo(self.ocr, clock=self.clock, wall=lambda: 1_700_000_000.0, cache_ttl_s=0.0)
        handler = dc.make_dashboard_handler(
            lambda: b"<html></html>", lambda: {}, self.teleop, exhibit_demo=self.demo, ocr_admin=self.ocr,
            auth_username="TL", auth_password="tl-pass", enforce_single_controller=False, account_store=self.store,
            ephemeral=T.eo.EphemeralOverrides(None))
        self.srv, self.port = T.serve(handler)
        self.base = f"http://127.0.0.1:{self.port}"
        self.addCleanup(self._stop)
        self.admin = self.cookie("TL", "tl-pass")
        self.op = self.cookie("kari-op", T.OP_PASSWORD)
        self.guest = self.cookie("guest", "")

    def turn_on(self, body=None):
        return self.call("POST", "/api/exhibit_demo", body or {"enabled": True}, self.admin)


class OffByDefaultTest(DemoBase):
    def test_everything_404_when_off_and_ocr_untouched(self):
        self.start_demo()
        for p in ("/demo", "/demo/", "/demo/api/state", "/demo/img/main", "/demo/img/side", "/demo/anything"):
            code, _, body = raw_get(self.port, p)
            self.assertEqual(code, 404, p)
            self.assertNotIn(b"fakejpeg", body)
        self.assertEqual(self.ocr.calls, [])     # 停止中はOCRへ取りに行かない
        self.assertFalse(self.demo.enabled)

    def test_status_when_off(self):
        self.start_demo()
        d = self.call("GET", "/api/exhibit_demo", ck=self.guest)[1]
        self.assertEqual((d["enabled"], d["auto_off_min"], d["last_on_at"], d["path"]), (False, 0, None, "/demo"))
        self.assertEqual(self.ocr.calls, [])


class OnOffTest(DemoBase):
    def test_on_serves_without_login_then_off_404(self):
        self.start_demo()
        self.assertEqual(self.turn_on()[0], 200)
        code, hdr, body = raw_get(self.port, "/demo")                     # Cookieなし=来場者
        self.assertEqual(code, 200)
        self.assertIn(b"<!doctype html>", body)
        code, hdr, body = raw_get(self.port, "/demo/img/main")
        self.assertEqual((code, body, hdr["Content-Type"]), (200, JPEG, "image/jpeg"))
        self.assertEqual(raw_get(self.port, "/demo/img/side")[2], JPEG2)
        code, _, body = raw_get(self.port, "/demo/api/state")
        st = json.loads(body)
        self.assertTrue(st["enabled"])
        self.assertEqual(st["readings"], [{"label": "Aランチ", "value": "12"}])    # 読めている行だけ。生のOCR応答は出さない
        self.assertEqual(set(st["images"]), {"main", "side"})
        self.assertTrue(st["images"]["main"]["rev"])
        # 止める
        self.assertEqual(self.call("POST", "/api/exhibit_demo", {"enabled": False}, self.admin)[0], 200)
        for p in ("/demo", "/demo/api/state", "/demo/img/main", "/demo/img/side"):
            self.assertEqual(raw_get(self.port, p)[0], 404, p)

    def test_security_headers(self):
        self.start_demo()
        self.turn_on()
        _, hdr, _ = raw_get(self.port, "/demo")
        self.assertIn("default-src 'none'", hdr["Content-Security-Policy"])
        self.assertEqual(hdr["X-Content-Type-Options"], "nosniff")
        self.assertEqual(hdr["Cache-Control"], "no-store")
        self.assertNotIn("http", hdr["Content-Security-Policy"])

    def test_status_after_on(self):
        self.start_demo()
        self.turn_on()
        d = self.call("GET", "/api/exhibit_demo", ck=self.guest)[1]
        self.assertTrue(d["enabled"])
        self.assertEqual(d["last_on_at"], 1_700_000_000.0)
        self.assertEqual((d["image_count"], d["source"]), (2, "ocr"))
        self.assertIsNone(d["remaining_s"])

    def test_missing_image_is_404_when_on(self):
        self.start_demo()
        self.ocr.images = {}
        self.turn_on()
        self.assertEqual(raw_get(self.port, "/demo/img/main")[0], 404)
        st = json.loads(raw_get(self.port, "/demo/api/state")[2])
        self.assertEqual(st["images"], {"main": None, "side": None})

    def test_image_rev_changes_with_image(self):
        self.start_demo()
        self.turn_on()
        r1 = json.loads(raw_get(self.port, "/demo/api/state")[2])["images"]["main"]["rev"]
        self.ocr.images["preview"] = JPEG2
        r2 = json.loads(raw_get(self.port, "/demo/api/state")[2])["images"]["main"]["rev"]
        self.assertNotEqual(r1, r2)

    def test_non_jpeg_from_ocr_is_not_relayed(self):
        self.start_demo()
        self.ocr.images["preview"] = b"<html>secret</html>"
        self.turn_on()
        self.assertEqual(raw_get(self.port, "/demo/img/main")[0], 404)


class ScopeTest(DemoBase):
    def test_traversal_and_other_paths_rejected_even_when_on(self):
        self.start_demo()
        self.turn_on()
        bad = ["/demo/../", "/demo/../api/state", "/demo/img/../../api/state", "/demo/img/main/../../../etc/passwd",
               "/demo/%2e%2e/api/state", "/demo/img/%2e%2e/%2e%2e/etc/passwd", "/demo//etc/passwd", "/demo/etc/passwd",
               "/demo/img/", "/demo/img", "/demo/img/main.jpg", "/demo/img/main/", "/demo/img/%6d%61%69%6e", "/demo/api",
               "/demo/api/state/", "/demo/..%2f..%2fapi%2fstate", "/demo/img//C:/Windows/win.ini", "/demo/img/C:\\Windows\\win.ini",
               "/demo/index.html", "/demo/static/app.js", "/demo/api/ocr/state", "/demo/api/exhibit_demo"]
        for p in bad:
            code, _, body = raw_get(self.port, p)
            self.assertNotEqual(code, 200, p)
            self.assertNotIn(b"fakejpeg", body, p)
            self.assertNotIn(b"root:", body, p)

    def test_demo_does_not_open_the_dashboard(self):
        self.start_demo()
        self.turn_on()
        for p in ("/", "/api/state", "/api/exhibit_demo", "/api/ocr/state", "/api/ocr/preview.jpg", "/api/whoami", "/map_editor"):
            code, _, _ = raw_get(self.port, p)
            self.assertIn(code, (401, 302, 303, 403), p)      # ログインなしでは、従来どおり入れない
        # 起動していても、管理画面は /demo の外。/Demo(大文字)・/demo に似たパスは通常の認証の対象
        for p in ("/Demo", "/demox", "/demo.html"):
            self.assertNotEqual(raw_get(self.port, p)[0], 200, p)

    def test_only_get_is_served(self):
        self.start_demo()
        self.turn_on()
        for path in ("/demo", "/demo/api/state", "/demo/img/main"):
            code, d = self.call("POST", path, {"x": 1})        # ログインなしのPOST
            self.assertIn(code, (401, 403, 404), path)
            code, d = self.call("POST", path, {"x": 1}, self.admin)
            self.assertNotEqual(code, 200, path)


class PermissionTest(DemoBase):
    URL = "/api/exhibit_demo"

    def test_get_requires_login(self):
        self.start_demo()
        self.assertEqual(self.call("GET", self.URL)[0], 401)
        for ck in (self.guest, self.op, self.admin):
            self.assertEqual(self.call("GET", self.URL, ck=ck)[0], 200)

    def test_not_logged_in_and_guest(self):
        self.start_demo()
        self.assertEqual(self.call("POST", self.URL, {"enabled": True})[0], 401)
        code, d = self.call("POST", self.URL, {"enabled": True}, self.guest)
        self.assertEqual((code, d["error"]), (403, "guest_read_only"))
        self.assertEqual(self.call("POST", self.URL, {"enabled": False}, self.guest)[0], 403)   # 止めるのも書き込み扱い
        self.assertFalse(self.demo.enabled)

    def test_operator_cannot_start_without_grant(self):
        self.start_demo()
        code, d = self.call("POST", self.URL, {"enabled": True}, self.op)
        self.assertEqual((code, d["error"], d["missing"]), (403, "forbidden_capability", ["demo.control"]))
        self.assertEqual(self.call("POST", self.URL, {"auto_off_min": 5}, self.op)[0], 403)
        self.assertEqual(self.call("POST", self.URL, {"enabled": False, "auto_off_min": 5}, self.op)[0], 403)   # 止める以外が混ざれば demo.control
        self.assertFalse(self.demo.enabled)

    def test_operator_can_stop_without_grant(self):
        self.start_demo()
        self.turn_on()
        self.assertEqual(self.call("POST", self.URL, {"enabled": False}, self.op)[0], 200)
        self.assertFalse(self.demo.enabled)
        self.assertEqual(raw_get(self.port, "/demo")[0], 404)

    def test_operator_with_grant_can_start_and_set_minutes(self):
        self.start_demo(perms=["demo.control"])
        self.assertEqual(self.call("POST", self.URL, {"enabled": True, "auto_off_min": 30}, self.op)[0], 200)
        self.assertTrue(self.demo.enabled)
        self.assertEqual(self.call("GET", self.URL, ck=self.op)[1]["auto_off_min"], 30)

    def test_roles_table(self):
        r = roles.required_capabilities
        self.assertEqual(r("POST", self.URL, {"enabled": False}), ["demo.stop"])
        self.assertEqual(r("POST", self.URL, {"enabled": True}), ["demo.control"])
        self.assertEqual(r("POST", self.URL, {"auto_off_min": 3}), ["demo.control"])
        self.assertEqual(r("POST", self.URL, {"enabled": False, "auto_off_min": 3}), ["demo.control"])
        self.assertEqual(r("POST", self.URL, {}), ["demo.control"])
        self.assertEqual(r("POST", self.URL, None), ["demo.control"])
        self.assertEqual(r("POST", self.URL, {"enabled": 0}), ["demo.control"])      # falseに見える値は止める扱いにしない
        roles.validate_tables()
        self.assertIn("demo.control", roles.GRANTABLE)
        self.assertIn("demo.stop", roles.SAFE_FOR_ALL)
        self.assertNotIn("demo.control", roles.role_caps(roles.ROLE_OPERATOR))
        self.assertIn("demo.stop", roles.role_caps(roles.ROLE_OPERATOR))
        self.assertNotIn("demo.stop", roles.role_caps(roles.ROLE_VIEWER))
        self.assertIn("demo.control", roles.role_caps(roles.ROLE_OPERATOR, ["demo.control"]))
        self.assertIn("demo.control", roles.role_caps(roles.ROLE_ADMIN))


class UpdateTest(DemoBase):
    URL = "/api/exhibit_demo"

    def test_invalid_is_400_and_unchanged(self):
        self.start_demo()
        for body in ({}, {"enabled": "true"}, {"enabled": 1}, {"auto_off_min": -1}, {"auto_off_min": 1441}, {"auto_off_min": 1.5},
                     {"auto_off_min": "5"}, {"auto_off_min": True}, {"x": 1}, {"enabled": True, "x": 1}):
            code, d = self.call("POST", self.URL, body, self.admin)
            self.assertEqual((code, d["error"]), (400, "bad_request"), body)
        self.assertFalse(self.demo.enabled)
        self.assertEqual(self.demo.status()["auto_off_min"], 0)

    def test_not_available_without_controller(self):
        self.start_demo()
        # 別のハンドラ(exhibit_demo なし)
        handler = dc.make_dashboard_handler(
            lambda: b"<html></html>", lambda: {}, self.teleop, auth_username="TL", auth_password="tl-pass",
            enforce_single_controller=False, account_store=self.store, ephemeral=T.eo.EphemeralOverrides(None))
        srv, port = T.serve(handler)
        self.addCleanup(srv.shutdown)
        self.base = f"http://127.0.0.1:{port}"
        ck = self.cookie("TL", "tl-pass")
        self.assertEqual(self.call("POST", self.URL, {"enabled": True}, ck)[0], 404)
        self.assertEqual(self.call("GET", self.URL, ck=ck)[0], 404)
        self.assertEqual(raw_get(port, "/demo")[0], 401)       # 窓口がなければ、通常の認証へ


class AutoOffAndRestartTest(DemoBase):
    def test_auto_off_after_minutes(self):
        self.start_demo()
        self.assertEqual(self.turn_on({"enabled": True, "auto_off_min": 2})[0], 200)
        self.assertEqual(self.demo.status()["remaining_s"], 120)
        self.clock.t += 119
        self.assertEqual(raw_get(self.port, "/demo")[0], 200)
        self.assertEqual(self.demo.status()["remaining_s"], 1)
        self.clock.t += 2
        for p in ("/demo", "/demo/api/state", "/demo/img/main"):
            self.assertEqual(raw_get(self.port, p)[0], 404, p)
        self.assertFalse(self.call("GET", self.URL if False else "/api/exhibit_demo", ck=self.guest)[1]["enabled"])

    def test_default_has_no_timer(self):
        self.start_demo()
        self.turn_on()
        self.clock.t += 10 * 24 * 3600
        self.assertEqual(raw_get(self.port, "/demo")[0], 200)

    def test_changing_minutes_while_on_restarts_countdown_and_zero_clears(self):
        self.start_demo()
        self.turn_on({"enabled": True, "auto_off_min": 1})
        self.clock.t += 50
        self.call("POST", "/api/exhibit_demo", {"auto_off_min": 5}, self.admin)
        self.assertEqual(self.demo.status()["remaining_s"], 300)
        self.call("POST", "/api/exhibit_demo", {"auto_off_min": 0}, self.admin)
        self.assertIsNone(self.demo.status()["remaining_s"])
        self.clock.t += 99999
        self.assertTrue(self.demo.enabled)

    def test_minutes_while_off_do_not_turn_on(self):
        self.start_demo()
        self.call("POST", "/api/exhibit_demo", {"auto_off_min": 5}, self.admin)
        self.assertFalse(self.demo.enabled)
        self.turn_on()          # 起動時に、前に決めた分数が効く
        self.assertEqual(self.demo.status()["remaining_s"], 300)

    def test_restart_returns_to_off_and_nothing_saved(self):
        self.start_demo()
        self.turn_on({"enabled": True, "auto_off_min": 9})
        self.assertTrue(self.demo.enabled)
        fresh = ed.ExhibitDemo(self.ocr)                # 再起動相当(新しいインスタンス)
        self.assertFalse(fresh.enabled)
        self.assertEqual(fresh.status()["auto_off_min"], 0)
        self.assertIsNone(fresh.status()["last_on_at"])
        src = Path(ed.__file__).read_text(encoding="utf-8")
        self.assertNotRegex(src, r"open\([^)]*[\"']w")   # 状態をファイルに書かない
        self.assertNotIn("json.dump(", src)


class DirSourceTest(DemoBase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="exhibit_demo_"))
        self.addCleanup(shutil.rmtree, self.tmp, True)

    def make(self):
        d = ed.ExhibitDemo(None, image_dir=str(self.tmp), cache_ttl_s=0.0)
        self.start_demo(demo=d, ocr=FakeOcr())
        return d

    def test_latest_image_only_and_count(self):
        import os
        a, b = self.tmp / "a.jpg", self.tmp / "b.png"
        a.write_bytes(JPEG)
        b.write_bytes(PNG)
        os.utime(a, (1000, 1000))
        os.utime(b, (2000, 2000))
        (self.tmp / "notes.txt").write_bytes(b"secret")
        d = self.make()
        self.turn_on()
        code, hdr, body = raw_get(self.port, "/demo/img/main")
        self.assertEqual((code, body, hdr["Content-Type"]), (200, PNG, "image/png"))
        self.assertEqual(raw_get(self.port, "/demo/img/side")[0], 404)       # フォルダのときは前処理画像なし
        st = d.status()
        self.assertEqual((st["image_count"], st["source"], st["latest_at"]), (2, "dir", 2000))
        self.assertEqual(list(json.loads(raw_get(self.port, "/demo/api/state")[2])["images"]), ["main"])
        self.assertEqual(self.ocr.calls, [])      # OCRには触れない

    def test_fake_extension_symlink_subdir_oversize_ignored(self):
        (self.tmp / "evil.jpg").write_bytes(b"not an image at all")
        (self.tmp / "sub").mkdir()
        (self.tmp / "sub" / "x.jpg").write_bytes(JPEG)
        (self.tmp / "big.jpg").write_bytes(b"\xff\xd8\xff" + b"0" * (ed.MAX_IMAGE_BYTES + 10))
        outside = Path(tempfile.mkdtemp(prefix="outside_"))
        self.addCleanup(shutil.rmtree, outside, True)
        (outside / "o.jpg").write_bytes(JPEG)
        try:
            (self.tmp / "link.jpg").symlink_to(outside / "o.jpg")
        except (OSError, NotImplementedError):
            pass    # Windowsなどで作れないときは省略
        self.make()
        self.turn_on()
        self.assertEqual(raw_get(self.port, "/demo/img/main")[0], 404)
        self.assertEqual(self.demo.status()["image_count"], 1)    # 偽の拡張子(中身は画像でない)は数えるが、返さない。symlink・サブフォルダ・巨大は数えない

    def test_missing_dir_is_404(self):
        d = ed.ExhibitDemo(None, image_dir=str(self.tmp / "nope"), cache_ttl_s=0.0)
        self.start_demo(demo=d, ocr=FakeOcr())
        self.turn_on()
        self.assertEqual(raw_get(self.port, "/demo/img/main")[0], 404)

    def test_resolve_image_dir_param_and_env(self):
        import os
        self.assertEqual(ed.resolve_image_dir(""), "" if ed.ENV_IMAGE_DIR not in os.environ else os.environ[ed.ENV_IMAGE_DIR])
        old = os.environ.get(ed.ENV_IMAGE_DIR)
        try:
            os.environ[ed.ENV_IMAGE_DIR] = "/tmp/envdir"
            self.assertTrue(ed.resolve_image_dir("").endswith("envdir"))
            self.assertEqual(ed.resolve_image_dir("/x/param"), "/x/param")     # パラメータが優先
        finally:
            if old is None:
                os.environ.pop(ed.ENV_IMAGE_DIR, None)
            else:
                os.environ[ed.ENV_IMAGE_DIR] = old


class RateLimitTest(unittest.TestCase):
    def test_per_client_limit(self):
        clock = Clock()
        d = ed.ExhibitDemo(FakeOcr(), clock=clock, per_client_per_min=3, cache_ttl_s=0.0)
        d.update({"enabled": True})

        class H:
            client_address = ("10.0.0.5", 1)

            def __init__(self):
                self.status = None
                self.wfile = type("W", (), {"write": lambda s, b: None})()

            def send_response(self, c):
                self.status = c

            def send_header(self, *a):
                pass

            def end_headers(self):
                pass
        codes = []
        for _ in range(5):
            h = H()
            d.handle_get(h, "/demo/api/state")
            codes.append(h.status)
        self.assertEqual(codes, [200, 200, 200, 429, 429])


# ---------------------------------------------------------------- HTML
PAGE = ed.DEMO_HTML


class PageHtmlTest(unittest.TestCase):
    def test_no_external_resources(self):
        self.assertNotRegex(PAGE, r"https?://")
        self.assertNotRegex(PAGE, r"//[a-z0-9.-]+\.[a-z]{2,}/")
        self.assertNotRegex(PAGE, r"<link\b|@import|url\(|<script[^>]+src=|<iframe|<embed|<object")
        for img in re.findall(r"<img\b[^>]*>", PAGE):
            self.assertNotIn("src=", img)        # 画像のURLはJSが /demo/img/ だけに向ける
        urls = set(re.findall(r'"(/[^"\s]*)"', PAGE))
        self.assertTrue(all(u.startswith("/demo") for u in urls), urls)

    def test_16_9_without_scroll_structure(self):
        for needle in ("overflow:hidden", "--u:min(1vw,1.7778vh)", "calc(var(--u)*100)", "calc(var(--u)*56.25)",
                       "object-fit:contain", "max-width:100%", "max-height:100%", "minmax(0,", "position:absolute"):
            self.assertIn(needle, PAGE, needle)
        self.assertRegex(PAGE, r"html,body\{[^}]*height:100%[^}]*overflow:hidden")
        self.assertNotRegex(PAGE, r"overflow(-y|-x)?:\s*(auto|scroll)")
        self.assertNotRegex(PAGE.replace("1px solid", ""), r"\d+px")   # 長さは vw/vh 基準(--u)だけ。ピクセル固定を使わない(1pxの線を除く)
        self.assertIn('name="viewport"', PAGE)

    def test_wording_and_no_emoji(self):
        self.assertNotRegex(PAGE, "[\U0001F300-\U0001FAFF\u2600-\u27BF\u2B50\u2705]")
        for w in ("ラズパイ", "ラズベリー", "Raspberry", "raspi", "Raspi"):
            self.assertNotIn(w, PAGE)
        self.assertNotIn("innerHTML", PAGE)                      # OCRの文字は textContent だけで入れる

    def test_polls_and_swaps_without_reload(self):
        for needle in ("/demo/api/state", "setInterval(tick, 2000)", "revs[kind] !== info.rev", "textContent"):
            self.assertIn(needle, PAGE, needle)
        self.assertNotIn("location.reload", PAGE)

    @unittest.skipUnless(NODE, "node が無い")
    def test_script_syntax(self):
        js = PAGE[PAGE.index("<script>") + 8:PAGE.index("</script>")]
        p = Path(tempfile.mkdtemp()) / "demo.js"
        p.write_text(js, encoding="utf-8")
        r = subprocess.run([NODE, "--check", str(p)], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)


PAGES = L.pages()
PC = PAGES["HTML"]
PC_MARKUP, PC_JS, PC_SCRIPTS = L.split(PC)


class CardHtmlTest(unittest.TestCase):
    def test_ids_exist_once(self):
        for i in ("exhibitDemoCard", "edBadge", "edState", "edLastOn", "edRemain", "edCount", "edLatest", "edUrl", "edCopyBtn", "edLink",
                  "edAutoOff", "edStartBtn", "edStopBtn", "edHint"):
            self.assertEqual(len(re.findall(r'id="%s"' % i, PC_MARKUP)), 1, i)

    def test_capability_marks(self):
        card = PC_MARKUP[PC_MARKUP.index('id="exhibitDemoCard"'):PC_MARKUP.index('id="edHint"')]
        self.assertRegex(card, r'<button id="edStartBtn"[^>]*data-cap="demo\.control"')
        self.assertRegex(card, r'<button id="edStopBtn"[^>]*data-cap="demo\.stop"')
        self.assertRegex(card, r'data-cap="demo\.control"><label for="edAutoOff"')
        self.assertIn('target="_blank"', card)
        self.assertIn('rel="noopener"', card)
        self.assertIn("readonly", card)
        for text in ("展示デモ(OCR画像)", "起動する", "停止する", "コピー", "新しいタブで開く", "自動で止める", "画像の枚数", "最新の画像の時刻"):
            self.assertIn(text, card)
        self.assertNotRegex(card, "[\U0001F300-\U0001FAFF\u2600-\u27BF]")
        for w in ("ラズパイ", "ラズベリー", "Raspberry", "raspi", "Raspi"):
            self.assertNotIn(w, card)

    def test_js_wires_api_confirm_and_poll(self):
        js = PC_JS[PC_JS.index("展示デモ(OCR画像の公開ページ /demo)"):]
        js = js[:js.index("__ACCOUNTS_JS__") if "__ACCOUNTS_JS__" in js else 9000]
        for needle in ('"/api/exhibit_demo"', "enabled: true", "enabled: false", "auto_off_min", "confirm(", "NKField.poll(fetchEd", "clipboard"):
            self.assertIn(needle, js, needle)
        for w in ("ラズパイ", "ラズベリー", "Raspberry", "raspi", "Raspi"):
            self.assertNotIn(w, js)

    def test_constructor_param_and_wiring(self):
        src = (HERE.parent / "nokosahen_core" / "full_dashboard_node.py").read_text(encoding="utf-8")
        self.assertIn('declare_parameter("exhibit_demo_image_dir", "")', src)
        self.assertIn("exhibit_demo=self.exhibit_demo,", src)


class LineEndingTest(unittest.TestCase):
    def test_crlf_files_stay_crlf(self):
        pkg = HERE.parent / "nokosahen_core"
        for name in ("roles.py", "dashboard_common.py", "full_dashboard_node.py"):
            b = (pkg / name).read_bytes()
            self.assertEqual(b.count(b"\r\n"), b.count(b"\n"), name)


if __name__ == "__main__":
    unittest.main()
