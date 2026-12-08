"""班員の「iPad表示・音声一式」(2026-11-30、Jetson2稼働中の版)の取り込み(2026-12-01)のテスト。docs/jetson2_team_changes.md

実機・VOICEVOX・Ollama・スピーカー・ネットワークには接続しない。確認すること:
- 原本が third_party/team_ipad_voice_2026-11-30/ にそのまま残っていること(JSONの妥当性、Pythonの構文)
- 取り込み先 ipad_talk/ の JSON・構文・HTMLの参照先(talk_server に実在するAPIとページ)
- 原本との差が、意図した薄い差分だけであること(voice_bridge.py / talk_server.py / announce_engine.py / persona)
- 起動・停止スクリプトの要点(talk_server の起動、ポート8200、--all の既定がOllama/VOICEVOXを止めない)
- 班員版の新機能の基本動作(文の分割 SentenceChunker、読み変換 to_speech_text、キャッシュ破棄 discard、/stop_playback)
"""

import json
import os
import py_compile
import re
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_announce_loop as base  # noqa: E402  (環境変数とsounddevice等のスタブを先に整える)

vb = base.vb
ae = base.ae
REPO = Path(vb.__file__).resolve().parents[1]
ORIG = REPO / "third_party" / "team_ipad_voice_2026-11-30"
TALK = REPO / "ipad_talk"


def _text(p: Path) -> str:
    return p.read_bytes().decode("utf-8").replace("\r\n", "\n")


def _changed_lines(a: Path, b: Path) -> list:
    """aとbで、片方にしか無い行(順序・位置は問わない)。"""
    la, lb = _text(a).splitlines(), _text(b).splitlines()
    from collections import Counter
    ca, cb = Counter(la), Counter(lb)
    return list((ca - cb).elements()) + list((cb - ca).elements())


class OriginalsTests(unittest.TestCase):
    FILES = [
        "README.md", "start_voice_stack.sh", "stop_voice_stack.sh",
        "ipad_talk/food_dict.json", "ipad_talk/index.html", "ipad_talk/menu.json", "ipad_talk/mood.html",
        "ipad_talk/start.html", "ipad_talk/talk_server.py",
        "voice_bridge/announce_engine.py", "voice_bridge/persona_prompt.txt",
        "voice_bridge/voice_bridge_merged_20261030.py",
    ]

    def test_files_exist(self):
        for f in self.FILES:
            self.assertTrue((ORIG / f).is_file(), f)

    def test_json_valid(self):
        for f in ("ipad_talk/food_dict.json", "ipad_talk/menu.json"):
            json.loads((ORIG / f).read_text(encoding="utf-8"))

    def test_python_compiles(self):
        with tempfile.TemporaryDirectory() as d:
            for f in ("ipad_talk/talk_server.py", "voice_bridge/announce_engine.py",
                      "voice_bridge/voice_bridge_merged_20261030.py"):
                py_compile.compile(str(ORIG / f), cfile=os.path.join(d, "x.pyc"), doraise=True)


class IpadTalkTests(unittest.TestCase):
    def test_files_and_json(self):
        for f in ("talk_server.py", "start.html", "mood.html", "index.html", "menu.json", "food_dict.json"):
            self.assertTrue((TALK / f).is_file(), f)
        menu = json.loads((TALK / "menu.json").read_text(encoding="utf-8"))
        self.assertTrue(menu["days"])
        d = json.loads((TALK / "food_dict.json").read_text(encoding="utf-8"))
        self.assertIsInstance(d["readings"], dict)

    def test_talk_server_compiles(self):
        with tempfile.TemporaryDirectory() as d:
            py_compile.compile(str(TALK / "talk_server.py"), cfile=os.path.join(d, "x.pyc"), doraise=True)

    def test_data_files_identical_to_original(self):
        for f in ("menu.json", "food_dict.json", "start.html", "mood.html", "index.html"):
            self.assertEqual((TALK / f).read_bytes(), (ORIG / "ipad_talk" / f).read_bytes(), f)

    def test_talk_server_diff_is_only_env_config(self):
        changed = _changed_lines(TALK / "talk_server.py", ORIG / "ipad_talk" / "talk_server.py")
        joined = "\n".join(changed)
        for must in ("TALK_BRIDGE_URL", "OLLAMA_URL", "TALK_OLLAMA_MODEL"):
            self.assertIn(must, joined)
        # 【2026-12-01】管理画面連携の薄い追加(受付の有効/無効・GET /api/info・POST /api/accept)も含む。詳細は test_talk_admin.py
        for must in ("TALK_ACCEPT", "/api/info", "/api/accept", "ACCEPT_GATED_POST"):
            self.assertIn(must, joined)
        # 【2026-12-06】本体(1台目)のメニュー名・残数との同期(menu_sync.py に部品を分け、talk_server.py には呼び出しの差分だけ。docs/ipad_talk_menu_sync.md)で、
        # 差分の上限を 90 → 230 行にした(環境変数 TALK_MENU_SOURCE_URL の取り込み口と、気分・自由会話・/api/info・/api/live_menu の呼び出し)。
        self.assertIn("TALK_MENU_SOURCE_URL", joined)
        self.assertLess(len(changed), 230, changed)

    def test_html_api_references_exist_in_server(self):
        server = (TALK / "talk_server.py").read_text(encoding="utf-8")
        routes = set(re.findall(r'path == "(/[^"]*)"', server))
        for page in ("start.html", "mood.html", "index.html"):
            html = (TALK / page).read_text(encoding="utf-8")
            for api in set(re.findall(r"['\"`](/api/[a-z/]+)", html)):
                self.assertIn(api, routes, f"{page}: {api}")
            # ページ間リンク(/mood /start)
            for link in set(re.findall(r"location\.href\s*=\s*['\"](/[a-z]+)", html)):
                self.assertTrue(link in routes or link + ".html" in server, f"{page}: {link}")

    def test_html_has_no_external_resources(self):
        for page in ("start.html", "mood.html", "index.html"):
            html = (TALK / page).read_text(encoding="utf-8")
            self.assertNotRegex(html, r'(?:src|href)=["\']https?://', page)

    def test_default_ports_and_no_hardcoded_lan_ip(self):
        server = (TALK / "talk_server.py").read_text(encoding="utf-8")
        self.assertIn('"TALK_PORT", "8200"', server)
        self.assertIn("127.0.0.1:8100", server)
        self.assertIn("127.0.0.1:11434", server)
        self.assertNotRegex(server, r"192\.168\.\d+\.\d+")


class VoiceBridgeMergeTests(unittest.TestCase):
    def test_announce_engine_identical_to_original(self):
        self.assertEqual(_text(REPO / "voice_bridge" / "announce_engine.py"),
                         _text(ORIG / "voice_bridge" / "announce_engine.py"))

    def test_persona_identical_to_original(self):
        self.assertEqual(_text(REPO / "voice_bridge" / "persona_prompt.txt"),
                         _text(ORIG / "voice_bridge" / "persona_prompt.txt"))

    def test_voice_bridge_diff_is_only_known_items(self):
        changed = _changed_lines(REPO / "voice_bridge" / "voice_bridge.py",
                                 ORIG / "voice_bridge" / "voice_bridge_merged_20261030.py")
        joined = "\n".join(changed)
        # こちらの独自の直し(2026-11-05の読み取りタイムアウト)が残っていること + 食事辞書の既定の置き場
        self.assertIn("timeout = 15", joined)
        self.assertIn("_REPO_FOOD_DICT", joined)
        self.assertLess(len(changed), 12, changed)

    def test_crlf_kept(self):
        for f in ("voice_bridge.py", "announce_engine.py"):
            b = (REPO / "voice_bridge" / f).read_bytes()
            self.assertEqual(b.count(b"\n"), b.count(b"\r\n"), f)

    def test_defaults_from_team_latest(self):
        t = vb.VOICE_QUERY_TUNING
        self.assertEqual((t["speedScale"], t["pitchScale"]), (0.85, -0.04))
        self.assertTrue(vb.VOICE_STREAMING)  # 既定は有効(VOICE_STREAMING=0 で従来経路)

    def test_food_dict_default_is_repo_copy(self):
        if "FOOD_DICT_PATH" in os.environ:
            self.skipTest("FOOD_DICT_PATH が設定されている")
        self.assertEqual(Path(vb.KANA_DICT_PATH).resolve(), (TALK / "food_dict.json").resolve())

    def test_requirements_has_pykakasi(self):
        self.assertIn("pykakasi", (REPO / "voice_bridge" / "requirements.txt").read_text(encoding="utf-8"))


class SentenceChunkerTests(unittest.TestCase):
    def test_hard_ends_and_flush(self):
        c = vb.SentenceChunker()
        self.assertEqual(c.feed("こんにちは。"), [])  # 句点で終わるバッファは、次の文字が来るまで確定しない
        out = c.feed("きょうは")
        self.assertEqual(out, [("こんにちは。", True)])
        c.feed("いい天気")
        complete, tail = c.flush()
        self.assertEqual(complete, [])
        self.assertEqual(tail, "きょうはいい天気")

    def test_closers_stay_with_sentence(self):
        self.assertEqual(vb.split_for_speech("「はーい！」と言った。"), ["「はーい！」", "と言った。"])  # 閉じかっこは直前の文に付く
        self.assertEqual(vb.split_for_speech("すごい！？ほんとう。"), ["すごい！？", "ほんとう。"])

    def test_soft_split_on_comma_after_limit(self):
        c = vb.SentenceChunker(soft_limit=5)
        out = c.feed("あいうえおかき、くけこ。")
        self.assertEqual(out[0], ("あいうえおかき、", False))

    def test_split_for_speech(self):
        self.assertEqual(vb.split_for_speech("あ。い。う"), ["あ。", "い。", "う"])
        self.assertEqual(vb.split_for_speech(""), [])


class SpeechTextTests(unittest.TestCase):
    def setUp(self):
        self._orig = (vb.KANA_DICT_PATH, vb.KANA_ENABLED, vb._kakasi, dict(vb._kana_state))
        self.tmp = tempfile.mkdtemp(prefix="vb_kana_")
        self.dict_path = os.path.join(self.tmp, "food_dict.json")
        with open(self.dict_path, "w", encoding="utf-8") as f:
            json.dump({"readings": {"肉団子": "にくだんご"}}, f, ensure_ascii=False)
        vb.KANA_DICT_PATH = self.dict_path
        vb.KANA_ENABLED = True
        vb._kana_state.update(mtime=None, readings={}, keys=[])

    def tearDown(self):
        vb.KANA_DICT_PATH, vb.KANA_ENABLED, vb._kakasi = self._orig[:3]
        vb._kana_state.update(self._orig[3])

    def test_dictionary_replacement(self):
        self.assertIn("にくだんご", vb.to_speech_text("肉団子がおいしいよ"))

    def test_disabled_returns_input(self):
        vb.KANA_ENABLED = False
        self.assertEqual(vb.to_speech_text("肉団子"), "肉団子")

    def test_empty(self):
        self.assertEqual(vb.to_speech_text(""), "")

    def test_readings_tag_changes_with_dictionary(self):
        t1 = vb._readings_tag()
        with open(self.dict_path, "w", encoding="utf-8") as f:
            json.dump({"readings": {"肉団子": "にくだんご", "唐揚げ": "からあげ"}}, f, ensure_ascii=False)
        os.utime(self.dict_path, (1, 1))  # mtimeを確実に変える
        self.assertNotEqual(t1, vb._readings_tag())


class DiscardAndStopTests(unittest.TestCase):
    def test_cache_discard(self):
        cache = ae.AnnounceCache(os.path.join(tempfile.mkdtemp(prefix="vb_disc_"), "c"),
                                 synth=lambda t: b"RIFFdummy", tag="t", max_items=10)
        self.assertFalse(cache.discard("存在しない文"))
        cache.get("おすすめです")
        self.assertTrue(cache.discard("おすすめです"))
        self.assertFalse(cache.discard("おすすめです"))

    def test_stop_playback_is_allowed_route(self):
        src = (REPO / "voice_bridge" / "voice_bridge.py").read_bytes().decode("utf-8")
        self.assertIn('"/stop_playback"', src)
        self.assertIn('"/announce_discard"', src)
        self.assertTrue(callable(vb.stop_all_playback))


class StackScriptTests(unittest.TestCase):
    def read(self, name):
        return (REPO / "scripts" / "jetson2_setup" / name).read_text(encoding="utf-8")

    def test_start_has_talk_server_and_bgm_autostop(self):
        t = self.read("start_voice_stack.sh")
        self.assertIn("talk_server.py", t)
        self.assertIn("8200", t)
        self.assertIn("BGM_AUTOSTOP_SEC", t)
        self.assertIn("qwen2.5:7b", t)
        self.assertIn("VV_CPU_NUM_THREADS", t)
        self.assertIn("voice_bridge/voice_bridge.py", t)  # 班員の merged 名ではなく、リポジトリの本体を起動する
        self.assertNotIn("voice_bridge_merged", t)

    def test_start_has_no_secrets_or_lan_ip(self):
        t = self.read("start_voice_stack.sh")
        self.assertNotRegex(t, r"192\.168\.\d+\.\d+")
        self.assertNotIn("ts.net", t)

    def test_stop_default_keeps_ollama_and_voicevox(self):
        t = self.read("stop_voice_stack.sh")
        self.assertIn("kill_port 8100", t)
        self.assertIn('kill_port "${TALK_PORT:-8200}"', t)
        self.assertIn('"--all"', t)
        # 11434 / docker stop は --all のブロックの中だけ
        self.assertEqual(t.count("kill_port 11434"), 1)
        self.assertLess(t.index('"--all"'), t.index("kill_port 11434"))


if __name__ == "__main__":
    unittest.main()
