"""talk_server(ipad_talk/talk_server.py)の「管理画面連携」の薄い追加のテスト(2026-12-01)。

追加したのは、受付の有効/無効(環境変数 TALK_ACCEPT・POST /api/accept)、GET /api/info、受付が無効のときの拒否だけ。既定は原本と同じ(受付=有効)。
talk_server を実際には起動しない: ハンドラ(TalkHandler)をテストの中の 127.0.0.1 のポートで動かし、voice_bridge と Ollama は偽の http.server で置き換える。
"""
import importlib.util
import json
import os
import subprocess
import sys
import threading
import unittest
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
TALK_PY = REPO / "ipad_talk" / "talk_server.py"
SPEC = importlib.util.spec_from_file_location("talk_server_under_test", TALK_PY)
ts = importlib.util.module_from_spec(SPEC)
sys.modules["talk_server_under_test"] = ts
SPEC.loader.exec_module(ts)


class FakeBridge(BaseHTTPRequestHandler):
    """voice_bridge と Ollama の両方の代わり(同じポートで足りる)。"""
    posts = []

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
        if self.path in ("/status", "/api/tags"):
            return self._reply(200, {"speaking": False})
        self._reply(404, {})

    def do_POST(self):
        n = int(self.headers.get("Content-Length", "0"))
        body = json.loads(self.rfile.read(n).decode()) if n else {}
        FakeBridge.posts.append((self.path, body))
        self._reply(200, {"ok": True, "dropped": 0})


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
        with urllib.request.urlopen(req, timeout=10) as r:
            raw = r.read()
            return r.status, json.loads(raw) if r.headers.get_content_type() == "application/json" else raw
    except urllib.error.HTTPError as e:
        try:
            return e.code, json.loads(e.read().decode())
        finally:
            e.close()


class AcceptTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fake, fport = serve(FakeBridge)
        cls.saved = (ts.BRIDGE_BASE, ts.OLLAMA_URL, dict(ts._accept))
        ts.BRIDGE_BASE = f"http://127.0.0.1:{fport}"
        ts.OLLAMA_URL = f"http://127.0.0.1:{fport}/api/generate"
        cls.srv, cls.port = serve(ts.TalkHandler)

    @classmethod
    def tearDownClass(cls):
        for s in (cls.srv, cls.fake):
            s.shutdown()
            s.server_close()
        ts.BRIDGE_BASE, ts.OLLAMA_URL = cls.saved[0], cls.saved[1]
        ts._accept.update(cls.saved[2])

    def setUp(self):
        FakeBridge.posts = []
        ts._accept["enabled"] = True

    def test_info(self):
        code, d = call(self.port, "GET", "/api/info")
        self.assertEqual(code, 200)
        self.assertEqual((d["ok"], d["accept"], d["bridge_ok"], d["ollama_ok"]), (True, True, True, True))
        self.assertEqual(d["model"], ts.OLLAMA_MODEL)
        self.assertRegex(d["menu"]["first"], r"^\d{4}-\d{2}-\d{2}$")
        self.assertLessEqual(d["menu"]["first"], d["menu"]["last"])
        self.assertGreater(d["menu"]["count"], 0)
        self.assertEqual(FakeBridge.posts, [])  # 状態の取得は副作用なし

    def test_info_when_dependencies_down(self):
        saved = ts.BRIDGE_BASE, ts.OLLAMA_URL
        s, port = serve(FakeBridge)
        s.shutdown()
        s.server_close()
        ts.BRIDGE_BASE, ts.OLLAMA_URL = f"http://127.0.0.1:{port}", f"http://127.0.0.1:{port}/api/generate"
        try:
            code, d = call(self.port, "GET", "/api/info")
        finally:
            ts.BRIDGE_BASE, ts.OLLAMA_URL = saved
        self.assertEqual((code, d["bridge_ok"], d["ollama_ok"]), (200, False, False))

    def test_accept_toggle_and_validation(self):
        for bad in ({}, {"enabled": "false"}, {"enabled": 0}, {"enabled": None}):
            self.assertEqual(call(self.port, "POST", "/api/accept", bad)[0], 400, bad)
        self.assertTrue(ts._accept["enabled"])
        self.assertEqual(call(self.port, "POST", "/api/accept", {"enabled": False}), (200, {"ok": True, "accept": False}))
        self.assertEqual(call(self.port, "GET", "/api/info")[1]["accept"], False)
        self.assertEqual(call(self.port, "POST", "/api/accept", {"enabled": True})[1]["accept"], True)

    def test_disabled_rejects_speaking_and_generating_apis(self):
        call(self.port, "POST", "/api/accept", {"enabled": False})
        for path, body in (("/api/say", {"text": "テスト"}), ("/api/talk", {"text": "こんにちは"}), ("/api/mood", {"mood": "happy"}),
                           ("/api/nudge", {"name": "x"}), ("/api/play", {"kind": "greeting"}), ("/api/prepare", {}),
                           ("/api/chatter", {"screen": "mood"}), ("/api/point", {"slot": "A", "date": "2026-06-08"})):
            code, d = call(self.port, "POST", path, body)
            self.assertEqual((code, d["ok"], d["error"]), (503, False, "accept_disabled"), path)
        self.assertEqual(FakeBridge.posts, [])

    def test_disabled_still_allows_stop_pages_and_status(self):
        call(self.port, "POST", "/api/accept", {"enabled": False})
        self.assertEqual(call(self.port, "POST", "/api/stop", {})[0], 200)
        self.assertEqual(FakeBridge.posts, [("/stop_playback", {})])
        for path in ("/", "/mood", "/start", "/api/status", "/api/menu", "/api/scenario", "/api/info"):
            self.assertEqual(call(self.port, "GET", path)[0], 200, path)

    def test_enabled_behaves_as_original(self):
        code, d = call(self.port, "POST", "/api/say", {"text": "テスト"})
        self.assertEqual((code, d), (200, {"ok": True}))
        self.assertEqual(FakeBridge.posts, [("/speak", {"text": "テスト", "generate": False})])
        call(self.port, "POST", "/api/accept", {"enabled": False})
        call(self.port, "POST", "/api/accept", {"enabled": True})
        self.assertEqual(call(self.port, "POST", "/api/say", {"text": "もう一度"})[0], 200)


class EnvDefaultTests(unittest.TestCase):
    def test_env_default_parsing(self):
        code = ("import importlib.util;s=importlib.util.spec_from_file_location('t',%r);m=importlib.util.module_from_spec(s);"
                "s.loader.exec_module(m);print(m._accept['enabled'])" % str(TALK_PY))
        for val, want in ((None, "True"), ("1", "True"), ("0", "False"), ("off", "False"), ("False", "False"), ("yes", "True")):
            env = {k: v for k, v in os.environ.items() if k != "TALK_ACCEPT"}
            if val is not None:
                env["TALK_ACCEPT"] = val
            out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, env=env)
            self.assertEqual(out.stdout.strip(), want, (val, out.stderr))


if __name__ == "__main__":
    unittest.main()
