"""展示デモ「加工の途中経過」(2026-12-01追加)のテスト。

- /demo/api/state の stages(段階の一覧)・result、/demo/img/stage/<n>(正常・範囲外・整数以外・パストラバーサル・OFFで404)
- OcrAdminProxy.get_stages(偽のOCR管理サーバーで。未知の段階名・JPEGでない・壊れたbase64は捨てる)
- HTML: 外部URLなし、段階の表示の要素、動きを減らす設定、はみ出さないCSSの要点、node --check
- PCのローカル確認用の見本(scripts/pc/serve_all_local.py の make_sample_stages / SampleStages)

実行: python -m unittest discover -s test -p "test_exhibit_demo_stages.py"   (ros2_ws/src/nokosahen_core で)
"""
import base64
import importlib.util
import json
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))

import test_exhibit_demo as TD  # noqa: E402

from nokosahen_core import exhibit_demo as ed  # noqa: E402
from nokosahen_core.ocr_admin_proxy import OcrAdminProxy  # noqa: E402

NODE = shutil.which("node")
PAGE = ed.DEMO_HTML


def jpeg(tag):
    return b"\xff\xd8\xff\xe0" + tag * 30


KEYS = ("frame", "crop", "gray", "enlarge", "binary", "digits")


class StageOcr(TD.FakeOcr):
    """get_stages つきの偽OCR(OcrAdminProxy と同じ戻り値の形)。"""

    def __init__(self):
        super().__init__()
        self.stage_calls = 0
        self.stage_code = 200
        self.stages = [{"key": k, "w": 100 + i, "h": 50, "data": jpeg(k.encode())} for i, k in enumerate(KEYS)]
        self.value = 23

    def get_stages(self):
        self.stage_calls += 1
        if self.stage_code != 200:
            return self.stage_code, None
        return 200, {"slot": "A", "label": "Aランチ", "value": self.value, "stages": self.stages}


class StageHttpTest(TD.DemoBase):
    def setUp(self):
        self.o = StageOcr()
        self.start_demo(ocr=self.o)

    def test_state_lists_stages_and_result(self):
        self.turn_on()
        code, _, body = TD.raw_get(self.port, "/demo/api/state")
        self.assertEqual(code, 200)
        d = json.loads(body)
        self.assertEqual([s["key"] for s in d["stages"]], list(KEYS))
        self.assertEqual([s["index"] for s in d["stages"]], list(range(6)))
        for s in d["stages"]:
            self.assertEqual(set(s), {"index", "key", "name", "desc", "w", "h", "rev"})
            self.assertTrue(s["name"] and s["desc"] and re.fullmatch(r"[0-9a-f]{12}", s["rev"]))
            self.assertNotIn("data", s)
        self.assertEqual(d["stages"][1]["w"], 101)
        self.assertEqual(d["result"], {"label": "Aランチ", "value": "23"})

    def test_stage_images_served(self):
        self.turn_on()
        for i, k in enumerate(KEYS):
            code, h, body = TD.raw_get(self.port, f"/demo/img/stage/{i}")
            self.assertEqual(code, 200, i)
            self.assertEqual(body, jpeg(k.encode()))
            self.assertEqual(h["Content-Type"], "image/jpeg")
            self.assertIn("default-src 'none'", h["Content-Security-Policy"])
            self.assertEqual(h["Cache-Control"], "no-store")
        # クエリ(?v=rev)付きでも同じ
        self.assertEqual(TD.raw_get(self.port, "/demo/img/stage/2?v=abc")[0], 200)

    def test_out_of_range_non_integer_and_traversal_rejected(self):
        self.turn_on()
        bad = ["/demo/img/stage/6", "/demo/img/stage/7", "/demo/img/stage/99", "/demo/img/stage/-1", "/demo/img/stage/1.5",
               "/demo/img/stage/abc", "/demo/img/stage/", "/demo/img/stage", "/demo/img/stage/00x", "/demo/img/stage/1/",
               "/demo/img/stage/ 1", "/demo/img/stage/+1", "/demo/img/stage/100", "/demo/img/stage/0001",
               "/demo/img/stage/%31", "/demo/img/stage/1%00", "/demo/img/stage/../main", "/demo/img/stage/../../api/state",
               "/demo/img/stage/%2e%2e/main", "/demo/img/stage/..%2f..%2fapi%2fstate", "/demo/img/stage//1",
               "/demo/img/stage/C:\\Windows\\win.ini", "/demo/img/stage/1/../2", "/demo/img/stages/0", "/demo/stage/0",
               "/demo/img/stage/%EF%BC%91", "/demo/img/stage/\u0661"]
        for p in bad:
            try:
                code, _, body = TD.raw_get(self.port, p)
            except Exception:  # noqa: BLE001  (送れない形は、そもそも届かない)
                continue
            self.assertNotEqual(code, 200, p)
            self.assertNotIn(b"fakejpeg", body, p)
            self.assertNotIn(b"\xff\xd8\xff", body, p)

    def test_off_is_404_and_ocr_untouched(self):
        for p in ["/demo/api/state", "/demo/img/stage/0", "/demo/img/stage/5", "/demo/img/stage/x"]:
            self.assertEqual(TD.raw_get(self.port, p)[0], 404, p)
        self.assertEqual(self.o.stage_calls, 0)
        self.turn_on()
        self.assertEqual(TD.raw_get(self.port, "/demo/img/stage/0")[0], 200)
        self.call("POST", "/api/exhibit_demo", {"enabled": False}, self.admin)
        self.assertEqual(TD.raw_get(self.port, "/demo/img/stage/0")[0], 404)

    def test_no_stages_from_ocr_gives_empty_list_and_404(self):
        self.o.stage_code = 404
        self.turn_on()
        d = json.loads(TD.raw_get(self.port, "/demo/api/state")[2])
        self.assertEqual((d["stages"], d["result"]), ([], None))
        self.assertEqual(TD.raw_get(self.port, "/demo/img/stage/0")[0], 404)
        self.assertEqual(TD.raw_get(self.port, "/demo/img/main")[0], 200)   # 既存の画像は影響を受けない

    def test_ocr_down_is_not_fatal(self):
        self.o.stage_code = 502
        self.turn_on()
        self.assertEqual(TD.raw_get(self.port, "/demo/api/state")[0], 200)

    def test_bad_stage_data_is_dropped(self):
        self.o.stages = [{"key": "frame", "w": 1, "h": 1, "data": b"<html>"}, {"key": "evil", "w": 1, "h": 1, "data": jpeg(b"x")},
                         {"key": "crop", "w": 1, "h": 1, "data": jpeg(b"c")}]
        self.turn_on()
        d = json.loads(TD.raw_get(self.port, "/demo/api/state")[2])
        self.assertEqual([s["key"] for s in d["stages"]], ["crop"])
        self.assertEqual(TD.raw_get(self.port, "/demo/img/stage/0")[2], jpeg(b"c"))
        self.assertEqual(TD.raw_get(self.port, "/demo/img/stage/1")[0], 404)

    def test_rev_changes_with_image(self):
        self.turn_on()
        r1 = json.loads(TD.raw_get(self.port, "/demo/api/state")[2])["stages"][2]["rev"]
        self.o.stages[2] = {"key": "gray", "w": 9, "h": 9, "data": jpeg(b"Z")}
        r2 = json.loads(TD.raw_get(self.port, "/demo/api/state")[2])["stages"][2]["rev"]
        self.assertNotEqual(r1, r2)


class StageCacheTest(unittest.TestCase):
    def test_cache_ttl_limits_ocr_calls(self):
        clock = TD.Clock()
        o = StageOcr()
        d = ed.ExhibitDemo(o, clock=clock, cache_ttl_s=1.5)
        d.update({"enabled": True})
        for _ in range(5):
            d._stages()
        self.assertEqual(o.stage_calls, 1)
        clock.t += 1.6
        d._stages()
        self.assertEqual(o.stage_calls, 2)

    def test_disabled_never_calls_ocr(self):
        o = StageOcr()
        d = ed.ExhibitDemo(o, clock=TD.Clock())
        d.status()
        self.assertEqual(o.stage_calls, 0)


class FakeAdmin(BaseHTTPRequestHandler):
    payload = b"{}"
    code = 200

    def log_message(self, *a):
        pass

    def do_GET(self):  # noqa: N802
        if self.path.split("?")[0] != "/api/stages.json":
            self.send_response(404)
            self.send_header("Content-Length", "0")
            self.end_headers()
            return
        self.send_response(type(self).code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(type(self).payload)))
        self.end_headers()
        self.wfile.write(type(self).payload)


def b64(b):
    return base64.b64encode(b).decode("ascii")


class ProxyGetStagesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.srv = ThreadingHTTPServer(("127.0.0.1", 0), FakeAdmin)
        threading.Thread(target=cls.srv.serve_forever, daemon=True).start()
        cls.proxy = OcrAdminProxy(f"http://127.0.0.1:{cls.srv.server_address[1]}")

    @classmethod
    def tearDownClass(cls):
        cls.srv.shutdown()
        cls.srv.server_close()

    def set(self, obj=None, raw=None, code=200):
        FakeAdmin.payload = raw if raw is not None else json.dumps(obj).encode("utf-8")
        FakeAdmin.code = code

    def st(self, key, data=None, w=10, h=5):
        return {"key": key, "w": w, "h": h, "jpeg": b64(data if data is not None else jpeg(key.encode()))}

    def test_ok_sorted_and_filtered(self):
        self.set({"slot": "A", "label": "Aランチ", "value": 23, "stages": [
            self.st("binary"), self.st("frame"), self.st("nope"), self.st("crop", b"not jpeg"),
            {"key": "gray", "w": 1, "h": 1, "jpeg": "!!!not base64!!!"}, self.st("frame"), self.st("digits", w=0)]})
        code, res = self.proxy.get_stages()
        self.assertEqual(code, 200)
        self.assertEqual([s["key"] for s in res["stages"]], ["frame", "binary"])
        self.assertEqual(res["stages"][0]["data"], jpeg(b"frame"))
        self.assertEqual((res["slot"], res["label"], res["value"]), ("A", "Aランチ", 23))

    def test_none_valid_is_404(self):
        self.set({"stages": [self.st("crop", b"x")]})
        self.assertEqual(self.proxy.get_stages(), (404, None))

    def test_http_errors_and_garbage(self):
        self.set(raw=b"{}", code=404)
        self.assertEqual(self.proxy.get_stages(), (404, None))
        self.set(raw=b"{}", code=500)
        self.assertEqual(self.proxy.get_stages(), (502, None))
        self.set(raw=b"not json")
        self.assertEqual(self.proxy.get_stages(), (502, None))
        self.set(raw=b"[1]")
        self.assertEqual(self.proxy.get_stages(), (502, None))
        self.set(raw=b"x" * (OcrAdminProxy.MAX_STAGES_BYTES + 10))
        self.assertEqual(self.proxy.get_stages(), (502, None))

    def test_unconfigured_and_unreachable(self):
        self.assertEqual(OcrAdminProxy("").get_stages(), (404, None))
        self.assertEqual(OcrAdminProxy("http://127.0.0.1:9", timeout_s=0.5).get_stages(), (502, None))

    def test_stage_keys_match_demo_info(self):
        self.assertEqual(set(OcrAdminProxy.STAGE_KEYS), set(ed.STAGE_INFO))
        self.assertEqual(tuple(ed.STAGE_INFO), OcrAdminProxy.STAGE_KEYS)


class SnapshotSyncTest(TD.DemoBase):
    """左の画像と右の段階は、同じコマ(snap)から出す(2026-12-01)。"""

    def setUp(self):
        self.o = StageOcr()
        self.start_demo(ocr=self.o)
        self.turn_on()

    def state(self):
        return json.loads(TD.raw_get(self.port, "/demo/api/state")[2])

    def set_frame(self, tag):
        self.o.stages = [dict(st) for st in self.o.stages]
        self.o.stages[0]["data"] = jpeg(tag)

    def test_state_has_snap_and_left_is_stage0_of_same_snapshot(self):
        d = self.state()
        self.assertRegex(d["snap"], r"[0-9a-f]{12}")
        self.assertEqual(set(d["images"]), {"main"})                     # 左は stage 0 の情報だけ(別取得の side・main は無い)
        self.assertEqual(d["images"]["main"]["rev"], d["stages"][0]["rev"])
        self.assertEqual(d["images"]["main"]["at"], 1_700_000_000.0)
        n = len(self.o.calls)
        self.state()
        self.assertEqual(len(self.o.calls), n)                           # state は preview.jpg を取りに行かない(負荷を増やさない)

    def test_snap_changes_with_any_stage_and_is_stable_otherwise(self):
        a = self.state()["snap"]
        self.assertEqual(self.state()["snap"], a)
        self.set_frame(b"new")
        b = self.state()["snap"]
        self.assertNotEqual(a, b)

    def test_image_with_snap_returns_exactly_that_snapshot(self):
        a = self.state()
        self.set_frame(b"new")
        b = self.state()
        self.assertNotEqual(a["snap"], b["snap"])
        # 次のコマが来たあとでも、前のコマの snap を付ければ、前のコマの画像(左=stage0 も右も)が返る
        old0 = TD.raw_get(self.port, f"/demo/img/stage/0?s={a['snap']}")
        new0 = TD.raw_get(self.port, f"/demo/img/stage/0?s={b['snap']}")
        self.assertEqual(old0[2], jpeg(b"frame"))
        self.assertEqual(new0[2], jpeg(b"new"))
        self.assertEqual(TD.raw_get(self.port, f"/demo/img/stage/1?s={a['snap']}")[2], jpeg(b"crop"))
        self.assertEqual(TD.raw_get(self.port, f"/demo/img/stage/1?s={b['snap']}")[2], jpeg(b"crop"))

    def test_unknown_or_malformed_snap_is_404_never_another_snapshot(self):
        self.state()
        for q in ("s=000000000000", "s=zzzzzzzzzzzz", "s=", "s=../main", "s=%2e%2e", "s=" + "a" * 13):
            code, _, body = TD.raw_get(self.port, "/demo/img/stage/0?" + q)
            self.assertEqual(code, 404, q)
            self.assertNotIn(b"\xff\xd8\xff", body)

    def test_old_snaps_are_dropped_beyond_keep_limit(self):
        first = self.state()["snap"]
        for i in range(ed.KEEP_SNAPS + 1):
            self.set_frame(b"n%d" % i)
            self.state()
        self.assertEqual(TD.raw_get(self.port, f"/demo/img/stage/0?s={first}")[0], 404)
        self.assertLessEqual(len(self.demo._snaps), ed.KEEP_SNAPS)

    def test_snaps_cleared_on_stop_and_off_is_404(self):
        a = self.state()["snap"]
        self.call("POST", "/api/exhibit_demo", {"enabled": False}, self.admin)
        self.assertEqual(TD.raw_get(self.port, f"/demo/img/stage/0?s={a}")[0], 404)
        self.assertEqual(self.demo._snaps, {})

    def test_fallback_to_main_when_no_stages(self):
        self.o.stage_code = 404
        d = self.state()
        self.assertEqual((d["snap"], d["stages"]), ("", []))
        self.assertEqual(set(d["images"]), {"main", "side"})
        self.assertTrue(d["images"]["main"]["rev"])
        self.assertEqual(TD.raw_get(self.port, "/demo/img/main")[0], 200)


class SnapshotPageJsTest(unittest.TestCase):
    def test_preload_then_swap_structure(self):
        js = PAGE[PAGE.index("<script>") + 8:PAGE.index("</script>")]
        for needle in ('"?s=" + encodeURIComponent(snap)',                  # 全画像に同じ snap を付ける
                       '"/demo/img/stage/0" + q',                             # 左はスナップショットの1段目
                       "function loadSnap(", "function commitSnap(",
                       "im.onload =", "im.onerror =", "if (--left === 0) done()",  # 全部そろってから done
                       "commitSnap(d, mainImg, figImgs)",
                       "replaceChild(mainImg, oldMain)",                      # 読み込み済みの img そのものを差し替える(再取得しない)
                       "if (failed) { loadingSnap = \"\"; return; }",          # 失敗: 何も差し替えない(前のコマのまま)
                       "if (d.snap !== shownSnap && !loadingSnap) loadSnap(d)",
                       "if (stIdx >= stN) stIdx = 0;",                        # 段階の番号は保つ
                       "setImg(\"main\", imgs.main || null)"):               # 段階なしのフォールバック
            self.assertIn(needle, js, needle)
        # 読み込み前に、表示中のDOM・段階の番号を触らない: loadSnap 内では figs/bar/stIdx を変更しない
        body = js[js.index("function loadSnap("):js.index("function commitSnap(")]
        for forbidden in ('el("stFigs")', 'el("stBar")', "stIdx", 'el("mainImg")', "replaceChild", "appendChild"):
            self.assertNotIn(forbidden, body, forbidden)
        # 段階の画像の src は、commit の前(detached)でだけ設定する
        commit = js[js.index("function commitSnap("):js.index("function showStep(")]
        self.assertNotIn(".src =", commit)
        self.assertNotIn("innerHTML", js)

    def test_csp_img_src_unchanged_and_no_blob_data(self):
        self.assertIn("img-src 'self';", ed._CSP)
        self.assertNotRegex(PAGE, r"blob:|data:|createObjectURL")


class StagePageHtmlTest(unittest.TestCase):
    def test_no_external_resources(self):
        self.assertNotRegex(PAGE, r"https?://")
        self.assertNotRegex(PAGE, r"<link\b|@import|url\(|<script[^>]+src=|<iframe|<embed|<object")
        urls = set(re.findall(r'"(/[^"\s]*)"', PAGE))
        self.assertTrue(all(u.startswith("/demo") for u in urls), urls)
        self.assertIn("/demo/img/stage/", PAGE)

    def test_stage_elements_and_reduced_motion(self):
        for needle in ('id="stageBox"', 'id="stFigs"', 'id="stName"', 'id="stDesc"', 'id="stBar"', "手順 ", "STEP_MS = 3500",
                       "setInterval(function () { if (stN)", "prefers-reduced-motion", "@keyframes fill", "textContent"):
            self.assertIn(needle, PAGE, needle)
        self.assertNotIn("innerHTML", PAGE)
        # 動きを減らす設定: 切り替えのタイマーを使わず、全段階を並べる
        self.assertIn("!reduce && !stTimer", PAGE)
        m = re.search(r"@media \(prefers-reduced-motion:reduce\)\{(.*?)\n\}", PAGE, re.S)
        self.assertIsNotNone(m)
        self.assertIn(".fig{display:flex;}", m.group(1))
        self.assertIn("grid-template-columns:repeat(", m.group(1))

    def test_fits_16_9_without_overflow(self):
        for needle in (".stfigs{flex:1 1 0;min-height:0", ".fimg{flex:1 1 0;min-height:0", ".fimg img{display:block;max-width:100%;max-height:100%;object-fit:contain",
                       ".side.st{grid-template-rows:minmax(0,", "overflow:hidden", "text-overflow:ellipsis"):
            self.assertIn(needle, PAGE, needle)
        self.assertNotRegex(PAGE, r"overflow(-y|-x)?:\s*(auto|scroll)")
        self.assertNotRegex(PAGE.replace("1px solid", ""), r"\d+px")

    def test_wording_and_no_emoji(self):
        names = " ".join(n + d for n, d in ed.STAGE_INFO.values())
        for text in (PAGE, names):
            self.assertNotRegex(text, "[\U0001F300-\U0001FAFF\u2600-\u27BF\u2B50\u2705]")
            for w in ("ラズパイ", "ラズベリー", "Raspberry", "raspi"):
                self.assertNotIn(w, text)
        for w in ("Otsu", "ROI", "OCR", "二値化", "大津"):     # 段階の名前・説明は、専門用語を使わない
            self.assertNotIn(w, names)

    @unittest.skipUnless(NODE, "node が無い")
    def test_script_syntax(self):
        js = PAGE[PAGE.index("<script>") + 8:PAGE.index("</script>")]
        p = Path(tempfile.mkdtemp()) / "demo.js"
        p.write_text(js, encoding="utf-8")
        r = subprocess.run([NODE, "--check", str(p)], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)


class LocalSampleTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        spec = importlib.util.spec_from_file_location("serve_all_local", HERE.parents[3] / "scripts" / "pc" / "serve_all_local.py")
        cls.m = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.m)

    def test_sample_stages_are_valid_png_in_order(self):
        st = self.m.make_sample_stages(23)
        self.assertEqual([k for k, *_ in st], list(KEYS))
        for k, w, h, data in st:
            self.assertEqual(data[:8], b"\x89PNG\r\n\x1a\n", k)
            self.assertEqual(int.from_bytes(data[16:20], "big"), w, k)
            self.assertEqual(int.from_bytes(data[20:24], "big"), h, k)
        self.assertEqual(st[3][1], st[2][1] * 2)    # 拡大は2倍

    def test_demo_with_sample_source_exposes_stages(self):
        d = ed.ExhibitDemo(None, tempfile.mkdtemp(), stage_source=self.m.SampleStages(57))
        d.update({"enabled": True})
        s = d._stages()
        self.assertEqual([x["key"] for x in s["stages"]], list(KEYS))
        self.assertEqual(s["value"], "57")
        self.assertTrue(all(x["ctype"] == "image/png" for x in s["stages"]))

    def test_without_source_dir_mode_has_no_stages(self):
        d = ed.ExhibitDemo(None, tempfile.mkdtemp())
        d.update({"enabled": True})
        self.assertIsNone(d._stages())


if __name__ == "__main__":
    unittest.main()
