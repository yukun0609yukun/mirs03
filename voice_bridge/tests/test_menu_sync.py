"""talk_server(ipad_talk/talk_server.py)の「本体(1台目)のメニュー名・残数との同期」のテスト(2026-12-06、docs/ipad_talk_menu_sync.md)。

talk_server も 本体 も実際には起動しない。本体は、テストの中の 127.0.0.1 のポートで動く偽の http.server、voice_bridge と Ollama も偽(プロンプトを記録する)。
確認すること:
- 環境変数(TALK_MENU_SOURCE_URL)が空なら、従来と同じ動き(通信しない・プロンプトも応答も変わらない・mood.html も変えない)
- 設定したとき: 名前と残数(多い順)・売り切れ・残りわずかがプロンプトに入る。売り切れはおすすめしない(返答に名前が出たら使わない)。残数が不明な項目は残数を言わない
- 取得失敗・古い・壊れた応答・空の一覧は menu.json だけに戻り、残数の話をしない
- /api/info・/api/status の menu_sync、/api/live_menu、気分の画面への残数表示(live_stock.js)の読み込み
実行: python -m unittest discover -s voice_bridge/tests -p "test_menu_sync.py"
"""
import importlib.util
import json
import sys
import threading
import time
import unittest
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
TALK_DIR = REPO / "ipad_talk"
SPEC = importlib.util.spec_from_file_location("talk_server_menu_sync_under_test", TALK_DIR / "talk_server.py")
ts = importlib.util.module_from_spec(SPEC)
sys.modules["talk_server_menu_sync_under_test"] = ts
SPEC.loader.exec_module(ts)
ms = ts.live      # 本体との同期の部品 (ipad_talk/menu_sync.py)


class FakeBackend(BaseHTTPRequestHandler):
    """voice_bridge と Ollama の代わり。Ollama へのプロンプトを記録し、reply を返す。"""
    prompts = []
    replies = []          # 先頭から順に返す(尽きたら最後の値)
    speaks = []

    def log_message(self, *a):
        pass

    def _reply(self, code, obj):
        d = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(d)))
        self.end_headers()
        self.wfile.write(d)

    def do_GET(self):
        if self.path.startswith("/status") or self.path == "/api/tags":
            return self._reply(200, {"speaking": False, "queue_length": 0})
        self._reply(404, {})

    def do_POST(self):
        n = int(self.headers.get("Content-Length", "0"))
        body = json.loads(self.rfile.read(n).decode()) if n else {}
        if self.path == "/api/generate":
            FakeBackend.prompts.append(body.get("prompt", ""))
            r = FakeBackend.replies
            text = r.pop(0) if len(r) > 1 else (r[0] if r else "")
            return self._reply(200, {"response": text})
        if self.path == "/speak":
            FakeBackend.speaks.append(body.get("text"))
        self._reply(200, {"ok": True})


class FakeHonbu(BaseHTTPRequestHandler):
    """本体(1台目)の /api/menu_snapshot の代わり。"""
    mode = "ok"
    body = {}
    hits = 0

    def log_message(self, *a):
        pass

    def do_GET(self):
        FakeHonbu.hits += 1
        m = FakeHonbu.mode
        if self.path != "/api/menu_snapshot":
            self.send_response(404)
            self.end_headers()
            return
        if m == "sleep":
            time.sleep(1.5)
        if m == "status500":
            self.send_response(500)
            self.end_headers()
            return
        raw = b"{not json" if m == "broken" else (b"x" * (ms.MENU_SOURCE_MAX_BYTES + 10) if m == "huge" else json.dumps(FakeHonbu.body).encode())
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        try:
            self.wfile.write(raw)
        except OSError:
            pass


def serve(handler):
    srv = ThreadingHTTPServer(("127.0.0.1", 0), handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv, srv.server_address[1]


def call(port, method, path, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", data=data, method=method,
                                 headers={"Content-Type": "application/json"} if data else {})
    try:
        with urllib.request.urlopen(req, timeout=15) as r:
            raw = r.read()
            return r.status, json.loads(raw) if r.headers.get_content_type() == "application/json" else raw
    except urllib.error.HTTPError as e:
        try:
            return e.code, json.loads(e.read().decode())
        finally:
            e.close()


def snap(items, age=1.0, **extra):
    return dict({"ok": True, "version": 1, "updated_at": "2026-12-06T12:00:00+09:00", "age_s": age, "items": items}, **extra)


def it(name, remaining, initial=100, sold_out=None):
    return {"key": name, "name": name, "initial": initial, "remaining": remaining,
            "sold_out": (remaining == 0) if sold_out is None and remaining is not None else sold_out, "source": "unknown"}


# 日付モードの検証に使う日(menu.json の先頭の日)の A/B/C の名前
_MENU = json.loads((TALK_DIR / "menu.json").read_text(encoding="utf-8"))
DAY = _MENU["days"][0]
DATE = DAY["date"]
NAMES = {s: DAY["menus"][s]["name"] for s in "ABC"}
FIXED = {s: ts.MEALS[mid]["name"] for s, mid in ts.DEFAULT_SLOT_MEALS.items()}


class Base(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fake, fport = serve(FakeBackend)
        cls.honbu, cls.hport = serve(FakeHonbu)
        cls.saved = (ts.BRIDGE_BASE, ts.OLLAMA_URL, dict(ts._accept), ms.MENU_SOURCE_URL, ms.MENU_SOURCE_TTL,
                     ms.MENU_SOURCE_TIMEOUT, ms.MENU_SOURCE_STALE_SEC)
        ts.BRIDGE_BASE = f"http://127.0.0.1:{fport}"
        ts.OLLAMA_URL = f"http://127.0.0.1:{fport}/api/generate"
        cls.srv, cls.port = serve(ts.TalkHandler)
        cls.honbu_url = f"http://127.0.0.1:{cls.hport}/api/menu_snapshot"

    @classmethod
    def tearDownClass(cls):
        for s in (cls.srv, cls.fake, cls.honbu):
            s.shutdown()
            s.server_close()
        (ts.BRIDGE_BASE, ts.OLLAMA_URL, acc, ms.MENU_SOURCE_URL, ms.MENU_SOURCE_TTL,
         ms.MENU_SOURCE_TIMEOUT, ms.MENU_SOURCE_STALE_SEC) = cls.saved
        ts._accept.update(acc)

    def setUp(self):
        FakeBackend.prompts, FakeBackend.replies, FakeBackend.speaks = [], [""], []
        FakeHonbu.mode, FakeHonbu.body, FakeHonbu.hits = "ok", snap([]), 0
        ts._accept["enabled"] = True
        ms.MENU_SOURCE_URL = self.honbu_url
        ms.MENU_SOURCE_TTL = 0          # 毎回取り直す(TTLのテストだけ別に値を入れる)
        ms.MENU_SOURCE_TIMEOUT = 3
        ms.MENU_SOURCE_STALE_SEC = 120
        ms._live.update(items=[], attempt=0.0, fetched=0.0, data_age=None, ok=None, error="", attempt_wall=None, success_wall=None)

    def snapshot(self, items, **kw):
        FakeHonbu.body = snap(items, **kw)


class StockPrompt(Base):
    def test_prompt_has_names_and_counts_sorted_by_remaining(self):
        self.snapshot([it("カレー", 3), it("Aランチ", 12, initial=40), it("麺", 0), it("Bランチ", 40)])
        p = ts.build_prompt("おすすめは?")
        self.assertIn("いまのメニューと残数", p)
        block = p.split("いまのメニューと残数")[1].split("メニューやおすすめ")[0]
        lines = [ln for ln in block.splitlines() if ln.startswith("- ")]
        self.assertEqual(lines, ["- Bランチ: 残り40食", "- Aランチ: 残り12食", "- カレー: 残り3食 (残りわずか)", "- 麺: 売り切れ"])
        self.assertIn("売り切れのメニューはおすすめしない", p)
        self.assertIn("残りわずかです", p)
        self.assertIn("残数が多いメニューを優先", p)
        self.assertIn("利用者の言葉: おすすめは?", p)

    def test_low_thresholds(self):
        self.assertEqual(ms.stock_state(3, 100), "low")          # 3食以下
        self.assertEqual(ms.stock_state(4, 100), "low")         # 4食でも初期の20%以下
        self.assertEqual(ms.stock_state(21, 100), "ok")
        self.assertEqual(ms.stock_state(20, 100), "low")
        self.assertEqual(ms.stock_state(4, 4000), "low")
        self.assertEqual(ms.stock_state(4, None), "ok")
        self.assertEqual(ms.stock_state(4, 20), "low")           # 初期の20%ちょうどは残りわずか
        self.assertEqual(ms.stock_state(5, 20), "ok")
        self.assertEqual(ms.stock_state(0, 20), "soldout")
        self.assertEqual(ms.stock_state(None, 20), "unknown")
        self.assertEqual(ms.stock_state(None, 20, True), "soldout")

    def test_unknown_remaining_says_unknown_and_never_a_number(self):
        self.snapshot([it("カレー", None, initial=50), it("Aランチ", 12)])
        p = ts.build_prompt("x")
        self.assertIn("- カレー: 残数は不明", p)
        self.assertNotIn("カレー: 残り", p)

    def test_talk_endpoint_sends_it_to_ollama(self):
        self.snapshot([it("Aランチ", 12), it("麺", 0)])
        FakeBackend.replies = ["Aランチがおすすめだよ。"]
        code, d = call(self.port, "POST", "/api/talk", {"text": "なにがおすすめ?", "greeting": False})
        self.assertEqual((code, d["ok"]), (200, True))
        self.assertIn("- Aランチ: 残り12食", FakeBackend.prompts[-1])
        self.assertIn("- 麺: 売り切れ", FakeBackend.prompts[-1])

    def test_names_are_sanitized(self):
        self.snapshot([{"name": " あ" * 50, "initial": 5, "remaining": 5, "extra": "秘密", "password": "x"},
                       {"name": "", "remaining": 1}, "x", {"name": 3}])
        items = ms.live_menu_items()
        self.assertEqual(len(items), 1)
        self.assertLessEqual(len(items[0]["name"]), 40)
        self.assertNotIn("extra", items[0])


class Fallback(Base):
    def assert_fallback(self, error=None):
        self.assertEqual(ms.live_menu_items(), [])
        p = ts.build_prompt("おすすめは?")
        self.assertEqual(p, ts.PERSONA + "\n利用者の言葉: おすすめは?\n" + "のこさへんの返答:")
        self.assertNotIn("残り", p)
        st = ms.menu_sync_status()
        self.assertEqual(st["enabled"], True)
        self.assertFalse(st["usable"])
        if error:
            self.assertEqual((st["ok"], st["error"]), (False, error))
        return st

    def test_disabled_by_default_is_the_old_behavior(self):
        ms.MENU_SOURCE_URL = ""
        self.assertEqual(ts.build_prompt("x"), ts.PERSONA + "\n利用者の言葉: x\n" + "のこさへんの返答:")
        self.assertEqual(ms.live_menu_items(), [])
        st = ms.menu_sync_status()
        self.assertEqual((st["enabled"], st["ok"], st["usable"], st["count"], st["error"]), (False, None, False, 0, ""))
        code, d = call(self.port, "GET", "/api/info")
        self.assertEqual(d["menu_sync"]["enabled"], False)
        self.assertEqual(FakeHonbu.hits, 0)       # 通信しない
        self.assertEqual((TALK_DIR / "mood.html").read_bytes(), call(self.port, "GET", "/mood")[1])
        FakeBackend.replies = ["あたたかい味だよ。\nやさしい味がするよ。"]
        code, d = call(self.port, "POST", "/api/mood", {"mood": "happy"})
        self.assertEqual((code, d["meal"], "stock" in d), (200, ts.MOODS["happy"]["meal"], False))
        self.assertEqual(FakeHonbu.hits, 0)

    def test_default_env_is_empty_and_ttl_default(self):
        import os
        import subprocess
        out = subprocess.run([sys.executable, "-c", "import importlib.util as u;s=u.spec_from_file_location('t',r'%s');m=u.module_from_spec(s);s.loader.exec_module(m);print(repr(m.MENU_SOURCE_URL),m.MENU_SOURCE_TTL)" % (TALK_DIR / "menu_sync.py")],
                             capture_output=True, text=True, env={k: v for k, v in os.environ.items() if not k.startswith("TALK_MENU")})
        self.assertEqual(out.stdout.strip(), "'' 15.0", out.stderr)

    def test_http_500(self):
        FakeHonbu.mode = "status500"
        self.assert_fallback("http_500")

    def test_broken_json_and_wrong_shape(self):
        FakeHonbu.mode = "broken"
        self.assert_fallback("bad_response")
        FakeHonbu.mode, FakeHonbu.body = "ok", {"ok": True, "items": "x"}
        self.assert_fallback("bad_response")
        FakeHonbu.body = {"ok": False, "items": []}
        self.assert_fallback("bad_response")
        FakeHonbu.body = [1, 2]
        self.assert_fallback("bad_response")

    def test_too_large(self):
        FakeHonbu.mode = "huge"
        self.assert_fallback("too_large")

    def test_unreachable(self):
        s, port = serve(FakeHonbu)
        s.shutdown()
        s.server_close()
        ms.MENU_SOURCE_URL = f"http://127.0.0.1:{port}/api/menu_snapshot"
        self.assert_fallback("connection_failed")

    def test_timeout(self):
        FakeHonbu.mode = "sleep"
        ms.MENU_SOURCE_TIMEOUT = 0.3
        t0 = time.monotonic()
        self.assert_fallback("timeout")
        self.assertLess(time.monotonic() - t0, 3)

    def test_stale_and_unknown_age_are_not_used(self):
        self.snapshot([it("Aランチ", 12)], age=300.0)
        st = self.assert_fallback()
        self.assertEqual((st["ok"], st["stale"], st["count"]), (True, True, 1))
        self.snapshot([it("Aランチ", 12)], age=None)
        st = self.assert_fallback()
        self.assertEqual((st["ok"], st["stale"], st["age_s"]), (True, True, None))
        self.snapshot([it("Aランチ", 12)], age=119.0)
        self.assertEqual(len(ms.live_menu_items()), 1)

    def test_data_goes_stale_after_fetch(self):
        ms.MENU_SOURCE_TTL = 3600
        self.snapshot([it("Aランチ", 12)], age=100.0)
        self.assertEqual(len(ms.live_menu_items()), 1)
        ms._live["fetched"] -= 30        # 取得から30秒たった = データは130秒前のもの
        self.assertEqual(ms.live_menu_items(), [])

    def test_empty_list_is_not_used(self):
        self.snapshot([])
        st = self.assert_fallback()
        self.assertEqual((st["ok"], st["count"]), (True, 0))

    def test_failure_after_success_drops_old_data(self):
        self.snapshot([it("Aランチ", 12)])
        self.assertEqual(len(ms.live_menu_items()), 1)
        FakeHonbu.mode = "status500"
        self.assert_fallback("http_500")        # 前の成功を使い回さない(嘘の残数を言わない)

    def test_ttl_caches(self):
        ms.MENU_SOURCE_TTL = 3600
        self.snapshot([it("Aランチ", 12)])
        for _ in range(4):
            ms.live_menu_items()
            ts.build_prompt("x")
        self.assertEqual(FakeHonbu.hits, 1)
        ms.MENU_SOURCE_TTL = 0
        ms.live_menu_items()
        self.assertEqual(FakeHonbu.hits, 2)

    def test_mood_falls_back_to_menu_json_without_stock(self):
        FakeHonbu.mode = "status500"
        FakeBackend.replies = [f"{NAMES['B']}はいかが。\nやさしい味がするよ。"]
        code, d = call(self.port, "POST", "/api/mood", {"mood": "calm", "date": DATE})
        self.assertEqual((code, d["ok"], "stock" in d), (200, True, False))
        self.assertNotIn("残り", FakeBackend.prompts[-1])
        self.assertNotIn("[", FakeBackend.prompts[-1].split("今日のメニュー")[1].split("この3品")[0])


class MoodWithStock(Base):
    def test_day_mode_prompt_has_counts_and_soldout_is_not_recommended(self):
        self.snapshot([it(NAMES["A"], 0), it(NAMES["B"], 2, initial=50), it(NAMES["C"], 30)])
        # 1回目: 売り切れの A を勧める返答 → 使わない。2回目(生成し直し): C を勧める返答 → 使う
        FakeBackend.replies = [f"{NAMES['A']}はいかが。\nやさしい味がするよ。", f"{NAMES['C']}はいかがかしら。\nさくさくして美味しいよ。"]
        code, d = call(self.port, "POST", "/api/mood", {"mood": "happy", "date": DATE})
        self.assertEqual((code, d["meal"]), (200, "C"))
        p = FakeBackend.prompts[0]
        self.assertIn(NAMES["A"] + " [売り切れ]", p)
        self.assertIn(NAMES["B"] + " [残り2食・残りわずか]", p)
        self.assertIn(NAMES["C"] + " [残り30食]", p)
        self.assertIn("売り切れのメニューはおすすめしない", p)
        self.assertEqual(d["stock"]["A"]["state"], "soldout")
        self.assertEqual(d["stock"]["B"]["label"], "残り2食")
        self.assertEqual(d["stock"]["C"]["remaining"], 30)
        self.assertNotIn(NAMES["A"], d["say"])

    def test_day_mode_all_replies_unusable_falls_back_to_available_slot(self):
        self.snapshot([it(NAMES["A"], 0), it(NAMES["B"], 5), it(NAMES["C"], 30)])
        FakeBackend.replies = [f"{NAMES['A']}はいかが。\nやさしい味がするよ。"]       # 何度生成しても売り切れを勧める
        code, d = call(self.port, "POST", "/api/mood", {"mood": "happy", "date": DATE})
        self.assertEqual((code, d["meal"]), (200, "C"))        # 残数の多い売り切れでない品(C)
        self.assertNotIn(NAMES["A"], d["say"])

    def test_scenario_slot_that_is_soldout_is_dropped(self):
        ts.set_scenario(2)       # 最初のおすすめは C
        try:
            self.snapshot([it(NAMES["A"], 20), it(NAMES["B"], 20), it(NAMES["C"], 0)])
            FakeBackend.replies = [f"{NAMES['A']}はいかがかしら。\nさくさくして美味しいよ。"]
            code, d = call(self.port, "POST", "/api/mood", {"mood": "happy", "date": DATE})
            self.assertEqual((code, d["meal"]), (200, "A"))
            self.assertNotIn("多めに残っている", FakeBackend.prompts[0])     # 売り切れの品を「多めに残っている」とは言わない
        finally:
            ts.set_scenario(None)

    def test_fixed_menu_mode_replaces_soldout_meal(self):
        mood = ts.MOODS["happy"]       # 既定は salmon (A)
        slot = {mid: s for s, mid in ts.DEFAULT_SLOT_MEALS.items()}[mood["meal"]]
        others = [s for s in "ABC" if s != slot]
        self.snapshot([it(FIXED[slot], 0), it(FIXED[others[0]], 5), it(FIXED[others[1]], 50)])
        FakeBackend.replies = [f"{FIXED[others[1]]}はいかがかしら。\nさくさくして美味しいよ。"]
        code, d = call(self.port, "POST", "/api/mood", {"mood": "happy"})
        self.assertEqual((code, d["meal"]), (200, ts.DEFAULT_SLOT_MEALS[others[1]]))
        self.assertIn("[残り50食]", FakeBackend.prompts[0])
        self.assertNotIn(FIXED[slot] + " (", FakeBackend.prompts[0].split("おすすめするメニュー:")[1].split("\n")[0])

    def test_unmatched_names_do_not_change_the_mood_flow(self):
        self.snapshot([it("まったく別のメニュー", 0)])
        FakeBackend.replies = [f"{NAMES['A']}はいかが。\nやさしい味がするよ。"]
        code, d = call(self.port, "POST", "/api/mood", {"mood": "happy", "date": DATE})
        self.assertEqual((code, d["ok"], "stock" in d), (200, True, False))
        self.assertNotIn("[", FakeBackend.prompts[0].split("今日のメニュー")[1].split("この3品")[0])

    def test_matching_rules(self):
        self.snapshot([it("Aランチ", 10), it("b定食", 4), it("カレーライス", 7)])
        got = ms.match_live_stock({"A": "鮭の定食", "B": "鶏のスープ", "C": "カレー"})
        self.assertEqual({s: i["name"] for s, i in got.items()}, {"A": "Aランチ", "B": "b定食", "C": "カレーライス"})
        self.snapshot([it("鮭の彩り定食", 10)])
        self.assertEqual(list(ms.match_live_stock({"A": "鮭の彩り定食", "B": "x", "C": "y"})), ["A"])
        self.assertEqual(ms.pick_slot({}, "A"), "A")


class StatusAndPages(Base):
    def test_info_has_menu_sync(self):
        self.snapshot([it("Aランチ", 12), it("麺", 0)], age=2.0)
        code, d = call(self.port, "GET", "/api/info")
        ms = d["menu_sync"]
        self.assertEqual((code, ms["enabled"], ms["ok"], ms["usable"], ms["count"], ms["stale"], ms["error"]),
                         (200, True, True, True, 2, False, ""))
        self.assertGreaterEqual(ms["age_s"], 2.0)
        self.assertRegex(ms["last_success_at"], r"^\d{4}-\d\d-\d\dT")
        self.assertEqual(set(ms), {"enabled", "ok", "usable", "count", "age_s", "stale", "last_attempt_at", "last_success_at", "error"})
        self.assertEqual(d["accept"], True)             # 既存の項目はそのまま

    def test_info_failure_state(self):
        FakeHonbu.mode = "status500"
        ms = call(self.port, "GET", "/api/info")[1]["menu_sync"]
        self.assertEqual((ms["ok"], ms["usable"], ms["error"], ms["last_success_at"]), (False, False, "http_500", None))
        self.assertIsNotNone(ms["last_attempt_at"])

    def test_status_relay_gets_menu_sync(self):
        self.snapshot([it("Aランチ", 12)])
        code, d = call(self.port, "GET", "/api/status")
        self.assertEqual((code, d["menu_sync"]["usable"], d["speaking"]), (200, True, False))
        ms.MENU_SOURCE_URL = ""
        self.assertEqual(call(self.port, "GET", "/api/status")[1]["menu_sync"]["enabled"], False)

    def test_live_menu_endpoint(self):
        self.snapshot([it(NAMES["A"], 9), it(NAMES["B"], 0), it("ほか", 4)])
        code, d = call(self.port, "GET", "/api/live_menu?date=" + DATE)
        self.assertEqual((code, d["ok"], d["enabled"]), (200, True, True))
        self.assertEqual({s: m["label"] for s, m in d["match"].items()}, {"A": "残り9食", "B": "売り切れ"})
        self.assertEqual([i["name"] for i in d["items"]], [NAMES["A"], "ほか", NAMES["B"]])
        self.assertTrue(d["menu_sync"]["usable"])
        self.assertNotIn("initial", json.dumps(d["items"]))
        ms.MENU_SOURCE_URL = ""
        d = call(self.port, "GET", "/api/live_menu")[1]
        self.assertEqual((d["enabled"], d["match"], d["items"]), (False, {}, []))

    def test_mood_page_loads_live_stock_only_when_enabled(self):
        enabled = call(self.port, "GET", "/mood")[1]
        self.assertIn(b'<script src="/live_stock.js"></script></body>', enabled)
        self.assertEqual(enabled.replace(b'<script src="/live_stock.js"></script>', b"", 1), (TALK_DIR / "mood.html").read_bytes())
        code, js = call(self.port, "GET", "/live_stock.js")
        self.assertEqual(code, 200)
        self.assertIn(b"/api/live_menu", js)
        ms.MENU_SOURCE_URL = ""
        self.assertNotIn(b"live_stock.js", call(self.port, "GET", "/mood")[1])

    def test_team_files_are_untouched(self):
        orig = REPO / "third_party" / "team_ipad_voice_2026-11-30" / "ipad_talk"
        for f in ("mood.html", "start.html", "index.html", "menu.json", "food_dict.json"):
            self.assertEqual((TALK_DIR / f).read_bytes(), (orig / f).read_bytes(), f)


class StartScript(unittest.TestCase):
    def test_script_has_the_variable_at_top_and_passes_it(self):
        text = (REPO / "scripts" / "jetson2_setup" / "start_voice_stack.sh").read_text(encoding="utf-8")
        i_var = text.index('TALK_MENU_SOURCE_URL="${TALK_MENU_SOURCE_URL-')
        self.assertLess(i_var, text.index("log() {"))               # スクリプトの先頭の変数にまとめてある
        self.assertIn("/api/menu_snapshot", text[i_var:i_var + 120])
        self.assertIn('TALK_MENU_SOURCE_URL="$TALK_MENU_SOURCE_URL"', text[text.index("talk_server: 起動します"):])


if __name__ == "__main__":
    unittest.main()
