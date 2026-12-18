#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
talk_server.py — iPad 対話ページの受け口サーバ (Jetson 上で稼働)

iPad のブラウザから送られた発話テキストを受け取り、Ollama で「のこさへん」の返答を生成し、
既存の voice_bridge (http://127.0.0.1:8100/speak) 経由でロボットに発声させる。

標準ライブラリのみで動作する (pip 依存なし)。
公開は Tailscale serve が担う前提なので、既定では 127.0.0.1 にバインドする。

環境変数:
  TALK_PORT           待ち受けポート (既定 8200)
  TALK_BIND           バインドアドレス (既定 127.0.0.1)
  SCENARIO_PHASE_SEC  残食デモのシナリオで、おすすめ対象が切り替わる間隔 (秒、既定 60)
  FOOD_DICT_PATH      食事辞書 (既定: このファイルの隣の food_dict.json。voice_bridge も同じファイルを読む)
  TALK_BRIDGE_URL     voice_bridge の URL (既定 http://127.0.0.1:8100)           [取り込み時に追加]
  OLLAMA_URL          Ollama の URL (既定 http://127.0.0.1:11434/api/generate)  [取り込み時に追加]
  TALK_OLLAMA_MODEL   Ollama のモデル (既定 qwen2.5:7b)                          [取り込み時に追加]
  TALK_ACCEPT         起動時の「受付」の既定 (1=受け付ける[既定]、0=発話・生成を伴うAPIを拒否)   [2026-12-01 管理画面連携で追加]
  TALK_MENU_SOURCE_URL  本体(1台目)のメニュー・残数スナップショットの URL (例 http://198.51.100.2:8090/api/menu_snapshot)。
                      既定は空 = 従来どおり menu.json だけを使う [2026-12-06 本体との同期で追加。docs/ipad_talk_menu_sync.md]
  TALK_MENU_SOURCE_TTL  スナップショットを使い回す秒数 (既定 15)
  REPLY_POOL_PATH     事前生成のセリフプール (既定: このファイルの隣の reply_pool.json)。無い・壊れているときは従来どおり生成する
  MOOD_POOL           1=気分ボタンの返答をプールから即答 [既定]、0=従来どおり LLM で生成   [2026-12-11 テンポ改善で追加]
  CHATTER_POOL        1=待機中のひとりごとをプールから即答 [既定]、0=従来どおり LLM で生成 [2026-12-11 テンポ改善で追加]
  LLM_OFF             1=/api/mood・/api/chatter で Ollama を一切呼ばない (プール → 固定文)。既定 0   [2026-12-11 全音声化で追加]
                      (/api/talk と /api/point は対象外。プール・固定文は voice_bridge の /announce で事前合成 wav を鳴らす)
班員の原本は third_party/team_ipad_voice_2026-11-30/ipad_talk/ にそのまま残してある。
差分: 環境変数3つ (TALK_BRIDGE_URL / OLLAMA_URL / TALK_OLLAMA_MODEL) と、管理画面連携の薄い追加
(GET /api/info と POST /api/accept、受付が無効のときの拒否)。既定は原本と同じ動作 (受付=有効)。
"""

import collections
import json
import math
import os
import random
import re
import sys
import threading
import time
import unicodedata
import urllib.error
import urllib.request
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlencode, urlsplit

# ---- 設定 ----
PORT = int(os.environ.get("TALK_PORT", "8200"))
BIND = os.environ.get("TALK_BIND", "127.0.0.1")

# 【2026-12-01 取り込み時の差分】接続先を環境変数で変えられるようにした(既定は班員版と同じ。voice_bridge/Ollamaと同じJetson2上で動かす前提)。
BRIDGE_BASE = os.environ.get("TALK_BRIDGE_URL", "http://127.0.0.1:8100").rstrip("/")
BRIDGE_TIMEOUT = 10  # voice_bridge への呼び出しタイムアウト (秒)

OLLAMA_URL = os.environ.get("OLLAMA_URL", "http://127.0.0.1:11434/api/generate")
OLLAMA_MODEL = os.environ.get("TALK_OLLAMA_MODEL", "qwen2.5:7b")
OLLAMA_TIMEOUT = 60  # 生成タイムアウト (秒)

# 【2026-12-01 管理画面連携】「受付」の有効/無効 (メモリ内のみ。再起動で TALK_ACCEPT の既定に戻る)。
# 無効のあいだは、発話・生成を伴うAPIを 503 で断る。ページ (GET) と /api/stop・/api/info・/api/accept は常に通す。
_accept = {"enabled": os.environ.get("TALK_ACCEPT", "1").strip().lower() not in ("0", "false", "off", "no")}
ACCEPT_GATED_POST = frozenset({
    "/api/talk", "/api/mood", "/api/nudge", "/api/point", "/api/prepare", "/api/play", "/api/chatter", "/api/say",
})
INFO_PROBE_TIMEOUT = 2  # /api/info が voice_bridge・Ollama を確かめるときのタイムアウト (秒)

# /api/talk の時間稼ぎの固定文 (従来の GREETING_TEXT。気分ページのあいさつとは別)
TALK_GREETING_TEXT = "こんにちは。"
FALLBACK_REPLY = "ごめんね、うまく聞き取れなかったよ。もう一度言ってくれるかい？"

MAX_BODY = 64 * 1024  # リクエストボディの上限 (バイト)
MAX_TEXT = 500        # 発話テキストの上限 (文字)

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
if BASE_DIR not in sys.path:      # 本体との同期の部品 (menu_sync.py。同じフォルダ)。テストが別の場所から読み込んでも見つかるように
    sys.path.insert(0, BASE_DIR)
import menu_sync as live  # noqa: E402
INDEX_PATH = os.path.join(BASE_DIR, "index.html")
MOOD_PATH = os.path.join(BASE_DIR, "mood.html")
START_PATH = os.path.join(BASE_DIR, "start.html")
MENU_PATH = os.path.join(BASE_DIR, "menu.json")
LIVE_STOCK_JS_PATH = os.path.join(BASE_DIR, "live_stock.js")


# 「のこさへん」のペルソナ指示
PERSONA = (
    "あなたは食堂ではたらくロボット「のこさへん」です。"
    "食堂のおばあちゃんのようなキャラクターで、温かく親しみやすく話します。\n"
    "話し方のルール:\n"
    "- 返事は短く、1〜2文にする。\n"
    "- ひらがなを多めにつかう。\n"
    "- 敬語にしすぎず、やさしい口調で話す。\n"
    "- 相手の言葉にきちんと答える。\n"
    "- 自分のことは「おばあちゃん」と呼ぶ。「わたし」「のこ」「のこさへん」とは言わない。\n"
    "- 出力は「のこさへん」の返答の文だけにする。説明・前置き・名前の表記・かぎかっこ・絵文字は書かない。\n"
)

# ---- 気分ボタンUI (mood.html) 用のデータ ----
# メニュー3品 (試作ページ mood-meal-tablet.html と同一)
MEALS = {
    "salmon": {"name": "鮭の彩り定食", "detail": "鮭の塩焼き・ごはん・小鉢"},
    "soup": {"name": "鶏だんごスープ膳", "detail": "ふんわり鶏だんご・野菜たっぷり"},
    "curry": {"name": "まろやか野菜カレー", "detail": "ごろごろ野菜・やさしい辛さ"},
}

# 気分ごとの説明・おすすめメニュー (試作の rank 先頭と同一)・固定文フォールバック
MOODS = {
    "happy": {
        "desc": "元気で、しっかり食べたい気分",
        "meal": "salmon",
        "say": "元気そうでうれしいわ。鮭の定食なんてどうかしら？ごはんも進むわよ。",
        "reason": "鮭とごはんでしっかり食べられるし、小鉢もついているのよ。",
    },
    "calm": {
        "desc": "ゆったり、ゆっくり味わいたい気分",
        "meal": "soup",
        "say": "ゆったりした気分なのね。やさしい味のスープ膳はいかが？",
        "reason": "あたたかいスープとふんわり鶏だんご。ゆっくり味わってね。",
    },
    "change": {
        "desc": "気分を変えたくて、いつもと違う味がいい気分",
        "meal": "curry",
        "say": "気分を変えたい日なのね。まろやか野菜カレーはいかが？野菜がごろごろ入っていて、食べごたえもあるわよ。",
        "reason": "いつもと少し違う味を楽しみたい日にぴったり。ごろごろ野菜のカレーで気分転換しましょう。",
    },
    "unsure": {
        "desc": "よくわからなくて迷っている気分",
        "meal": "salmon",
        "say": "迷っちゃうわよね。今日は人気の鮭の定食から見てみましょうか。",
        "reason": "みんなに人気の鮭の定食よ。迷ったときにおすすめなの。",
    },
}

# ---- 事前合成の固定アナウンス (気分ページ。voice_bridge の /announce_prepare で wav を作り、/announce で鳴らす) ----
GREETING_TEXT = "こんにちは、おつかれさま"
THANKS_TEXT = "いいチョイスだね。ゆっくり召し上がれ"
RECOMMEND_TEXT = "おばあちゃんのおすすめは{name}だよ"
# メニューカードをタップして選び直したときの一言 (共通文。/api/discard では破棄しない)
TAP_TEXT = "それも、おいしそうだよねぇ"
# 気分画面のひとりごとで定期的に流す自己紹介 (共通文。/api/discard では破棄しない)
INTRO_TEXT = "食堂のメニューおすすめロボット、のこさへんだよ。"
# 気分ボタンを押した直後の待ち文 (ページが /api/play kind=waiting で鳴らす。/api/prepare で事前合成) [2026-12-11 全音声化で追加]
WAITING_TEXT = "ちょっとまってね。いまのおすすめを考えてるよ。"
# プール・固定文を /announce で鳴らすときの id (voice_bridge の制約: 小文字始まり・[a-z0-9_]・32字以内)。
# 同じ id の待ちは最新だけ残るので、待ち文 (mood_waiting) とは別の id にして、待ち文の後ろに並ばせる
MOOD_REPLY_ANNOUNCE_ID = "mood_reply"
CHATTER_ANNOUNCE_ID = "mood_chatter"
# LLM で生成した返答を /speak で鳴らす前に、待ち文などのアナウンスが鳴り終わるのを待つ上限 (秒)
ANNOUNCE_QUIET_WAIT_MAX_SEC = 8.0
# 日付なしモードの A/B/C (固定メニュー MEALS)
DEFAULT_SLOT_MEALS = {"A": "salmon", "B": "soup", "C": "curry"}
# /api/playback: アナウンスを頼んでから鳴り終わるまでの見積もり (秒)。bridge の状態が取れなくても
# 「頼んだ直後〜鳴り終わる頃」は再生中とみなす (速度 0.85 で1文字あたり約0.2秒 + 開始までの遅れ)
ANNOUNCE_LEAD_SEC = 1.0
ANNOUNCE_SEC_PER_CHAR = 0.2

# ---- 日付モード (開始画面 start.html で選んだ日の A/B/C メニュー) 用 ----
# menu.json の各日の menus に入っているスロット名
MENU_SLOTS = ("A", "B", "C")
# 生成が使えなかったときの固定文 ({name} は A のメニュー名)
DAY_MOOD_FALLBACK_SAY = "{name}はいかがかしら？"
# 日付モードの出力例。その日の A/B/C とは無関係な固定メニュー (MEALS) の例を使う
DAY_MOOD_EXAMPLE_ID = "soup"
# 日付モードの2行目 (おすすめポイント) の出力例。その日のメニューとは無関係な文にする
POINT_EXAMPLE = "タンパク質が3品の中でいちばん多いのよ。力がつくよ！"
POINT_FALLBACK_BALANCE = "栄養のバランスがいいのよ。"

# ---- 残食デモのシナリオ (開始画面で選ぶ) ----
# おすすめスロットの並び。SCENARIO_PHASE_SEC ごとに次へ進み、最後まで行ったら先頭に戻る。
# None は「偏りなし (満遍なくアピール)」のフェーズ。
SCENARIOS = {
    1: (None, "A", "B"),
    2: ("C", "B"),
    3: ("A", "C", "B"),
}


def _phase_sec_from_env():
    """環境変数 SCENARIO_PHASE_SEC を秒数で返す。不正値なら既定の 60。"""
    try:
        v = float(os.environ.get("SCENARIO_PHASE_SEC", "60"))
    except ValueError:
        return 60.0
    return v if v > 0 else 60.0


SCENARIO_PHASE_SEC = _phase_sec_from_env()

# 現在のシナリオ (メモリ内のみ。サーバ再起動で解除される)
_scenario_state = {"scenario": None, "started": 0.0}  # started は time.monotonic()
_scenario_lock = threading.Lock()


def set_scenario(scenario):
    """シナリオを開始する (None で解除)。開始時刻はいま。"""
    with _scenario_lock:
        _scenario_state["scenario"] = scenario
        _scenario_state["started"] = time.monotonic()


def scenario_status():
    """現在のシナリオの状態を dict で返す
    (scenario, slot, phase_index, phase_sec, phase_remaining_sec)。
    """
    with _scenario_lock:
        scenario = _scenario_state["scenario"]
        started = _scenario_state["started"]
    phase_sec = SCENARIO_PHASE_SEC
    status = {
        "scenario": scenario, "slot": None, "phase_index": None,
        "phase_sec": int(phase_sec) if phase_sec == int(phase_sec) else phase_sec,
        "phase_remaining_sec": None,
    }
    if scenario is None:
        return status
    seq = SCENARIOS[scenario]
    elapsed = max(0.0, time.monotonic() - started)
    index = int(elapsed // phase_sec) % len(seq)
    status["slot"] = seq[index]
    status["phase_index"] = index
    status["phase_remaining_sec"] = max(1, math.ceil(phase_sec - (elapsed % phase_sec)))
    return status


def current_scenario_slot():
    """いまおすすめに固定するスロット (A/B/C) を返す。
    シナリオが無効、または偏りなしのフェーズなら None (呼び出し側は区別しない)。
    """
    return scenario_status()["slot"]


# プロンプトに添える出力例 (モデルにはそのまま写さないよう指示する)
# /api/nudge の固定文 ({name} はおすすめのメニュー名)
NUDGE_TEXT = "どう？{name}、おすすめだよ？"
MAX_NAME = 80  # /api/nudge で受け付けるメニュー名の上限 (文字)
# /api/mood 用: (声かけ, 理由)。対象メニューとは別のメニューの例を選んで使う
MOOD_EXAMPLES = {
    "salmon": (
        "今日もよく来てくれたわね。鮭の彩り定食はいかがかしら？",
        "こんがり焼いた鮭とごはんで、おなかも心もまんぞくよ。",
    ),
    "soup": (
        "ほっとしたい日なのね。鶏だんごスープ膳はどうかしら？",
        "ふんわりした鶏だんごと野菜で、からだがあたたまるのよ。",
    ),
    "curry": (
        "なにか変わったものが食べたいのね。まろやか野菜カレーはいかが？",
        "やさしい辛さで、ごろごろ野菜もたっぷり食べられるのよ。",
    ),
}
PLACEHOLDER_CHARS = "○〇"
# 行頭の見出し (例: 「1行目:」「2.」「- 」) を取り除くための正規表現
LINE_LABEL_RE = re.compile(r"^\s*(?:[-*・]\s*|[0-9０-９]+\s*(?:行目)?\s*[:：.．、)）]\s*)")
# qwen2.5 が出しがちな「N行目」の見出し (例: 「1行目：」「**2行目:**」「【1行目】」「1行目（声かけ）：」「1 行目 」)
LINE_HEADING_RE = re.compile(
    r"^\s*[*#【\[]*\s*(?:[0-9０-９]+|[一二])\s*行目\s*(?:[(（][^)）]{0,12}[)）])?\s*[】\]]?\s*\**\s*[:：]?\s*\**\s*"
)

# おいしそうに聞こえる擬音語の例 (プロンプトにそのまま入れる。使うかどうかは任意)
ONOMATOPOEIA_GUIDE = (
    "擬音語の例: カリカリ・パリパリ・シャキシャキ（せんべい、春巻き、じゃがいも、レタスなど）"
    "/ もっちり・もちもち（大福、みたらしだんご、白玉、パンケーキ）"
    "/ トロトロ・とろける（チーズ、角煮、山芋とろろ）"
    "/ ツルツル（うどん、葛きり）"
    "/ グツグツ・グビグビ（煮物、冷や酒）"
    "/ シュワシュワ（炭酸飲料、ラムネ）"
    "/ ピリピリ（唐辛子、キムチ、からいもの）"
)
ONOMATOPOEIA_NOTE = "擬音語は必須ではない。メニューに合うものがあれば使う。"

# ---- 食事辞書 (food_dict.json) ----
# 擬音語の例・味の表現をプロンプトへ差し込む。ファイルが無い/壊れているときは従来どおり (定数) で動く。
FOOD_DICT_PATH = os.environ.get("FOOD_DICT_PATH") or os.path.join(BASE_DIR, "food_dict.json")
FOOD_HINT_MAX_EXPRESSIONS = 6  # メニューのキーワードから拾う表現の上限
FOOD_HINT_TASTE_WORDS = 4      # taste_words から先頭何語を足すか


def _str_list(v):
    """文字列だけのリストなら空文字を除いて返す。それ以外は []。"""
    if not isinstance(v, list):
        return []
    return [x for x in v if isinstance(x, str) and x]


def load_food_dict(path=None):
    """食事辞書を読んで dict で返す。読めない・形式が違うなら None。"""
    path = path or FOOD_DICT_PATH
    try:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
    except FileNotFoundError:
        return None
    except Exception as e:
        log(f"food_dict: load failed ({path}): {e}")
        return None
    if not isinstance(data, dict):
        log(f"food_dict: not an object ({path})")
        return None
    return data


def build_onomatopoeia_guide(food_dict):
    """辞書の onomatopoeia から ONOMATOPOEIA_GUIDE と同じ形式の文を作る。作れなければ None。"""
    if not isinstance(food_dict, dict) or not isinstance(food_dict.get("onomatopoeia"), list):
        return None
    groups = []
    for g in food_dict["onomatopoeia"]:
        if not isinstance(g, dict):
            continue
        words = _str_list(g.get("words"))
        foods = g.get("foods")
        if not words or not isinstance(foods, str) or not foods:
            continue
        groups.append("・".join(words) + "（" + foods + "）")
    if not groups:
        return None
    return "擬音語の例: " + "/ ".join(groups)


def onomatopoeia_guide():
    """プロンプトに入れる擬音語の例。辞書から作れればそれ、無ければ定数 ONOMATOPOEIA_GUIDE。"""
    return build_onomatopoeia_guide(load_food_dict()) or ONOMATOPOEIA_GUIDE


def food_hint_line(meal, food_dict=None):
    """ひとりごと (taste/steer) 用に、メニューに合いそうな表現の1行を返す。辞書が無い・表現が無いなら ""。"""
    if food_dict is None:
        food_dict = load_food_dict()
    if not isinstance(food_dict, dict):
        return ""
    target = ""
    if isinstance(meal, dict):
        target = str(meal.get("name") or "") + " " + str(meal.get("detail") or "")
    expressions = []
    keywords = food_dict.get("menu_keywords")
    for entry in keywords if isinstance(keywords, list) else []:
        if not isinstance(entry, dict):
            continue
        if any(k in target for k in _str_list(entry.get("keys"))):
            for e in _str_list(entry.get("expressions")):
                if e not in expressions:
                    expressions.append(e)
    expressions = expressions[:FOOD_HINT_MAX_EXPRESSIONS]
    taste = food_dict.get("taste_words")
    words = []
    for t in taste if isinstance(taste, list) else []:
        if len(words) >= FOOD_HINT_TASTE_WORDS:
            break
        w = t.get("word") if isinstance(t, dict) else None
        if isinstance(w, str) and w:
            words.append(w)
    # taste_words は先頭4語。すでに表現に入っている語は重ねない
    items = expressions + [w for w in words if w not in expressions]
    if not items:
        return ""
    return "このメニューに合いそうな表現の例: " + "、".join(items) + "\n"

# ---- 待機中のひとりごと (/api/chatter) ----
CHATTER_NUM_PREDICT = 60  # すぐ返すため短めに生成する
CHATTER_MAX_CHARS = 60    # 整形後に切り詰める上限 (文字)
SAY_MAX_CHARS = 80        # /api/say で受け付ける上限 (文字)
CHATTER_FALLBACKS = {
    "mood": ("おなかすいたねぇ。ゆっくり選んでね。", "今日のメニュー、どれもおいしそうだよ。"),
    "meal": ("みんなおいしそうで、困っちゃうよねぇ。", "なやむねぇ。ゆっくりでいいよ。"),
}
CHATTER_RULES = (
    "\n出力のルール:\n"
    "- ちょうど1行だけ書く。50文字以内。\n"
    "- 見出し・番号・かぎかっこ・引用符は書かない。\n"
    "- 食堂のおばあちゃんらしい、あたたかい口調で。ひらがなを多めにつかう。\n"
    "- 日本語だけで書く。英語は使わない。\n"
    "- 今日のメニューにない食べ物の名前は言わない。\n"
    "- 文は短くして、必ず「。」で終える。\n"
)


def log(msg):
    """標準出力へタイムスタンプ付きでログを出す。"""
    ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    print(f"[{ts}] {msg}", flush=True)


# ---- 事前生成のセリフプール (reply_pool.json) [2026-12-11 テンポ改善で追加] ----
# 気分ボタンの返答 (/api/mood) と待機中のひとりごと (/api/chatter) を、LLM で生成せずにプールから即答する。
# プールが無い・壊れている・該当カテゴリが空のときは、従来どおり LLM 生成 → 固定文フォールバックに進む。
REPLY_POOL_PATH = os.environ.get("REPLY_POOL_PATH") or os.path.join(BASE_DIR, "reply_pool.json")


def _env_flag(name, default="1"):
    """環境変数を on/off で読む (0/false/off/no で off)。"""
    return os.environ.get(name, default).strip().lower() not in ("0", "false", "off", "no")


# 動作モード [2026-12-18 wav専用版で追加]: NOKOSAHEN_MODE=wav (既定) は事前生成wav+プール文だけで動き、
# Ollama を一切呼ばない (/api/talk・/api/point 含む)。=llm で従来のAI生成版に戻る。
# 個別スイッチ MOOD_POOL / CHATTER_POOL / LLM_OFF は llm モードでのみ効く (wav モードでは強制上書き)。
NOKOSAHEN_MODE = os.environ.get("NOKOSAHEN_MODE", "wav").strip().lower()
WAV_ONLY = NOKOSAHEN_MODE != "llm"
MOOD_POOL = True if WAV_ONLY else _env_flag("MOOD_POOL")
CHATTER_POOL = True if WAV_ONLY else _env_flag("CHATTER_POOL")
# 1 のとき /api/mood・/api/chatter は Ollama を一切呼ばない (プールが使えなければ固定文) [2026-12-11 全音声化で追加]
LLM_OFF = True if WAV_ONLY else _env_flag("LLM_OFF", "0")
POOL_PLACEHOLDER_RE = re.compile(r"\{(\w*)\}")
_pool_state = {"key": None, "data": {}}  # key はファイルの (mtime, size)。変わったら読み直す
_pool_last = {}                          # カテゴリごとに直前に使った文 (連続使用を避ける)
_pool_lock = threading.Lock()


def load_reply_pool():
    """reply_pool.json を dict で返す。mtime が変わっていれば読み直す。無い・壊れているときは {} (例外は投げない)。"""
    try:
        st = os.stat(REPLY_POOL_PATH)
        key = (st.st_mtime_ns, st.st_size)
    except OSError:
        key = "missing"
    with _pool_lock:
        if _pool_state["key"] == key:
            return _pool_state["data"]
    data = {}
    if key == "missing":
        log(f"pool: {REPLY_POOL_PATH} not found; using LLM generation")
    else:
        try:
            with open(REPLY_POOL_PATH, encoding="utf-8") as f:
                raw = json.load(f)
            if not isinstance(raw, dict):
                raise ValueError("top level must be a JSON object")
            data = raw
            log(f"pool: loaded {REPLY_POOL_PATH}")
        except (OSError, ValueError) as e:
            log(f"pool: could not read {REPLY_POOL_PATH}: {e}; using LLM generation")
    with _pool_lock:
        _pool_state["key"] = key
        _pool_state["data"] = data
    return data


def pool_pick(section, key, subs=None, require=()):
    """プールの section[key] から1本選び、{name} などを置換して返す。使える文が無ければ None。
    subs: 置換する値 ({"name": .., "value": ..})。subs に無いプレースホルダを含む文は選ばない
          (例: meal が無いひとりごとでは {name} 入りの文を選ばない)。
    require: 必ず含んでいなければならないプレースホルダ (声かけの {name} など)。
    同じカテゴリで直前に使った文は、候補が2本以上あれば避ける。
    """
    subs = subs or {}
    group = load_reply_pool().get(section)
    items = group.get(key) if isinstance(group, dict) else None
    if not isinstance(items, list):
        return None
    cands = []
    for t in items:
        if not isinstance(t, str) or not t.strip():
            continue
        names = set(POOL_PLACEHOLDER_RE.findall(t))
        if names <= set(subs) and set(require) <= names:
            cands.append(t)
    if not cands:
        return None
    cat = section + "." + key
    with _pool_lock:
        last = _pool_last.get(cat)
        choices = [t for t in cands if t != last] or cands
        text = random.choice(choices)
        _pool_last[cat] = text
    for k, v in subs.items():
        text = text.replace("{" + k + "}", str(v))
    return text.strip()


def pool_mood_reply(mood_key, name):
    """日付なしモードの /api/mood: (声かけ, 理由) をプールから返す。声かけが無ければ None。"""
    say = pool_pick("mood_say", mood_key, {"name": name}, require=("name",))
    if say is None:
        return None
    reason = pool_pick("point", "none", {"name": name})
    return say, reason  # reason が None なら呼び出し側で固定文にする


def pool_day_slot(mood_key, fixed, stock):
    """日付モードでプールを使うときのおすすめスロット。
    シナリオ固定があればそれ。無ければ気分の既定メニューに対応するスロットを、売り切れを避けて選ぶ。"""
    if fixed is not None:
        return fixed
    slot_of = {mid: s for s, mid in DEFAULT_SLOT_MEALS.items()}
    base = slot_of[MOODS[mood_key]["meal"]]
    return live.pick_slot(stock, base) if stock else base


def pool_day_mood_reply(mood_key, day, slot):
    """日付モードの /api/mood: (声かけ, おすすめポイント) をプールから返す。声かけが無ければ None。
    ポイントはサーバで計算した強み (_menu_strength_key) のカテゴリから選び、{value} に実際の値を入れる。"""
    name = day_meal(day, slot)["name"]
    say = pool_pick("mood_say", mood_key, {"name": name}, require=("name",))
    if say is None:
        return None
    rule = _menu_strength_key(day, slot)
    if rule is not None:
        point = pool_pick("point", rule[0], {"value": menu_strength(day, slot)[1], "name": name}, require=("value",))
        if point is None:
            point = best_point_fallback(day, slot)
    else:
        point = pool_pick("point", "none", {"name": name}) or POINT_FALLBACK_BALANCE
    return say, point


def pool_chatter_text(theme, meal=None):
    """/api/chatter: テーマのひとりごとをプールから1本返す。無ければ None。
    meal が無いテーマでは {name} 入りの文は選ばない。"""
    subs = {"name": meal["name"]} if meal else {}
    return pool_pick("chatter", theme, subs)


def build_prompt(user_text):
    """ペルソナ指示と利用者の発話からプロンプトを組み立てる。
    本体の残数が使えるとき (TALK_MENU_SOURCE_URL 設定済みで、取得できて新しい) は、いまのメニューと残数を足す。"""
    return (
        PERSONA
        + live.live_prompt_block()
        + "\n利用者の言葉: " + user_text + "\n"
        + "のこさへんの返答:"
    )


def build_mood_prompt(mood_key, meal_id=None, stock=None):
    """気分とおすすめメニューから、2行 (声かけ / 理由) を出させるプロンプトを組み立てる。
    meal_id: おすすめにするメニュー (既定は気分の既定)。stock: 本体の残数 ({slot: 項目}。無ければ従来どおり)。"""
    mood = MOODS[mood_key]
    meal_id = meal_id or mood["meal"]
    meal = MEALS[meal_id]
    stock = stock or {}
    slot_of = {mid: s for s, mid in DEFAULT_SLOT_MEALS.items()}
    # 出力例は対象とは別のメニューで書く (モデルが例をそのまま写しても対象メニューと混同しないように)
    example_id = next(mid for mid in MEALS if mid != meal_id)
    example = MOOD_EXAMPLES[example_id]
    # 本体の残数がわかるとき: ほかのメニューの残数も渡す (おすすめ以外を売り切れとして言わないため)
    others = "、".join(it["name"] + live.stock_suffix(it) for s, it in stock.items() if s != slot_of[meal_id] and live.stock_suffix(it))
    return (
        PERSONA
        + "\nお客さんがタブレットで今日の気分を選びました。\n"
        + "お客さんの気分: " + mood["desc"] + "\n"
        + "おすすめするメニュー: " + meal["name"] + " (" + meal["detail"] + ")" + live.stock_suffix(stock.get(slot_of[meal_id])) + "\n"
        + ("ほかのメニューの残数: " + others + "\n" if others else "")
        + live.stock_rules_text(stock)
        + "\n次の形式で、ちょうど2行だけ出力してください。ほかの行は書かないでください。\n"
        + "1行目: お客さんへの声かけ。「" + meal["name"] + "」という名前を必ず入れる。1〜2文。\n"
        + "2行目: そのメニューをすすめる理由。1文。\n"
        + "行の先頭に「1行目:」などの見出しや番号は書かないでください。\n"
        + "日本語だけで書くこと。英語は使わないでください。\n"
        + "おいしそうに聞こえるよう、メニューに合う擬音語を使ってもかまいません ("
        + ONOMATOPOEIA_NOTE + ")\n"
        + onomatopoeia_guide() + "\n"
        + "擬音語の例に出てくる食べ物は、ただの例です。今日のメニューにない食べ物の名前は言わないでください。\n"
        + "\n出力例 (これは別のメニューの例です。そのまま写さないでください):\n"
        + example[0] + "\n"
        + example[1] + "\n"
    )


def build_chatter_prompt(theme, meal=None):
    """待機中のひとりごと1行を出させるプロンプトを組み立てる。
    theme: "taste" (メニューの味の感想。meal 必須) / "hungry" / "relax" / "unsure" / "steer" (meal 必須)
    meal: {"name", "detail"}
    """
    if theme == "taste":
        task = (
            "お客さんがタブレットで今日の気分を選んでいるあいだに、ひとりごとをつぶやきます。\n"
            "今日のメニュー「" + meal["name"] + "」" + ("(" + meal["detail"] + ")" if meal.get("detail") else "")
            + " を食べたつもりで、おいしそうな味の感想をひとりごとで言ってください。\n"
        )
    elif theme == "hungry":
        task = (
            "お客さんがタブレットで今日の気分を選んでいるあいだに、ひとりごとをつぶやきます。\n"
            "「おなかすいたねぇ」のような、おなかがすいたというひとりごとを言ってください。\n"
        )
    elif theme == "relax":
        task = (
            "お客さんがタブレットで今日の気分を選んでいるあいだに、ひとりごとをつぶやきます。\n"
            "「ゆっくりメニューを選んでね」のような、あせらなくていいよというやさしい一言を言ってください。\n"
        )
    elif theme == "unsure":
        task = (
            "お客さんがメニューの画面で、どれにするか迷っています。\n"
            "「なやむねぇ」「みんなおいしそうで、こまっちゃうよねえ」のような、"
            "いっしょに迷ってあげるひとりごとを言ってください。\n"
        )
    elif theme == "steer":
        task = (
            "お客さんがメニューの画面で、どれにするか迷っています。\n"
            "「なやむけど、きょうのおすすめは" + meal["name"] + "ね」のように、"
            "やさしく「" + meal["name"] + "」をすすめるひとりごとを言ってください。"
            "「" + meal["name"] + "」という名前を必ず入れてください。\n"
        )
    else:
        raise ValueError("unknown chatter theme: " + str(theme))
    guide = ""
    if theme in ("taste", "steer"):
        guide = (
            "おいしそうに聞こえるよう、合う擬音語を使ってもかまいません (" + ONOMATOPOEIA_NOTE + ")\n"
            + onomatopoeia_guide() + "\n"
            + "擬音語の例に出てくる食べ物は、ただの例です。今日のメニューにない食べ物の名前は言わないでください。\n"
            + food_hint_line(meal)
        )
    return (
        PERSONA + "\n" + task
        + guide
        + CHATTER_RULES
        + "\nのこさへんのひとりごと:"
    )


def sanitize_chatter(raw):
    """生成したひとりごとを整形する。使えなければ None。
    最初の空でない行 → 先頭の見出し (「1行目:」など) を除去 → 前後の引用符を除去 → 60文字で切る → 日本語チェック。
    """
    for ln in (raw or "").splitlines():
        line = clean_reply(ln)
        line = clean_reply(LINE_HEADING_RE.sub("", line))
        line = clean_reply(LINE_LABEL_RE.sub("", line))
        line = clean_reply(re.sub(r"^\s*のこさへん\s*[:：]?\s*", "", line))
        if line:
            break
    else:
        return None
    if len(line) > CHATTER_MAX_CHARS:
        # 途中でぶつ切りになると読み上げが不自然なので、制限内の最後の文末で切る。
        # 文末が無ければ使わず、呼び出し側の固定文フォールバックに任せる。
        head = line[:CHATTER_MAX_CHARS]
        cut = max(head.rfind("。"), head.rfind("！"), head.rfind("？"))
        if cut < 10:
            return None
        line = head[:cut + 1]
    line = clean_reply(line)
    if not line or has_placeholder(line) or not looks_japanese(line):
        return None
    return line


def load_menu():
    """menu.json を読み込んで dict で返す。読めない・形式が違う場合は None。
    将来の読み込み機能がファイルを差し替える想定なので、キャッシュせず毎回読み直す。
    """
    try:
        with open(MENU_PATH, "r", encoding="utf-8") as f:
            menu = json.load(f)
    except (OSError, ValueError) as e:
        log(f"menu.json read failed: {e}")
        return None
    if not isinstance(menu, dict) or not isinstance(menu.get("days"), list):
        log("menu.json read failed: unexpected format")
        return None
    return menu


def find_menu_day(menu, date_str):
    """menu から日付文字列 (例 "2026-06-08") の日を探して返す。
    見つからない、または A/B/C のメニュー名がそろっていない日は None。
    """
    if not menu or not isinstance(date_str, str):
        return None
    for day in menu.get("days", []):
        if not isinstance(day, dict) or day.get("date") != date_str:
            continue
        menus = day.get("menus")
        if not isinstance(menus, dict):
            return None
        for slot in MENU_SLOTS:
            m = menus.get(slot)
            if not isinstance(m, dict) or not isinstance(m.get("name"), str) or not m["name"]:
                return None
        return day
    return None


def day_meal(day, slot):
    """その日のスロット (A/B/C) のメニューを {"name", "detail"} で返す。"""
    m = day["menus"][slot]
    detail = m.get("detail")
    return {"name": m["name"], "detail": detail if isinstance(detail, str) else ""}


def meal_nutrients(day, slot):
    """その日のスロットの栄養素を {"kcal", "protein", "salt"} で返す。
    数値でない・欠けている項目は None。
    """
    m = day["menus"][slot]
    out = {}
    for key in ("kcal", "protein", "salt"):
        v = m.get(key)
        out[key] = v if isinstance(v, (int, float)) and not isinstance(v, bool) else None
    return out


def format_number(v):
    """栄養素の数値を文に入れる形にする (21.0 → "21"、18.6 → "18.6")。"""
    return f"{v:g}"


def nutrient_menu_lines(day, stock=None):
    """プロンプト用に、その日の3品の名前と栄養素を1品1行で並べる。
    カロリーは「キロカロリー」と書く (英字の kcal を写すと日本語チェックで弾かれるため)。
    stock があれば、対応する品の名前のうしろに本体の残数 ([残り12食] など) を足す。
    """
    stock = stock or {}
    lines = ""
    for slot in MENU_SLOTS:
        name = day_meal(day, slot)["name"]
        n = meal_nutrients(day, slot)
        parts = []
        if n["kcal"] is not None:
            parts.append("カロリー " + format_number(n["kcal"]) + "キロカロリー")
        if n["protein"] is not None:
            parts.append("タンパク質 " + format_number(n["protein"]) + "g")
        if n["salt"] is not None:
            parts.append("塩分 " + format_number(n["salt"]) + "g")
        lines += "- " + name + live.stock_suffix(stock.get(slot)) + (" (" + "、".join(parts) + ")" if parts else "") + "\n"
    return lines


# 「確かな強み」として見る栄養素: (キー, 表示名, 大きいほど強みか, 単位)。並び順が優先順
STRENGTH_RULES = (
    ("protein", "タンパク質", True, "g"),
    ("salt", "塩分", False, "g"),
    ("kcal", "カロリー", False, "キロカロリー"),
)


def _menu_strength_key(day, slot):
    """3品の比較で厳密にいちばん良い栄養素の (キー, 表示名, 大きいほど強みか, 単位) を返す。なければ None。
    タンパク質が最大 → 塩分が最小 → カロリーが最小 の順で、最初に当てはまるもの。
    (同じ値の品がある・数値が欠けている場合は「いちばん」とは言えないので当てはまらない扱い)
    """
    me = meal_nutrients(day, slot)
    others = [meal_nutrients(day, s) for s in MENU_SLOTS if s != slot]
    for key, label, larger, unit in STRENGTH_RULES:
        if me[key] is None or any(o[key] is None for o in others):
            continue
        if larger:
            ok = all(me[key] > o[key] for o in others)
        else:
            ok = all(me[key] < o[key] for o in others)
        if ok:
            return key, label, larger, unit
    return None


def menu_strength(day, slot):
    """対象メニューの確かな強みを (栄養素名, 値の文字列) で返す。例: ("タンパク質", "26.2g")。なければ None。"""
    rule = _menu_strength_key(day, slot)
    if rule is None:
        return None
    key, label, _larger, unit = rule
    return label, format_number(meal_nutrients(day, slot)[key]) + unit


def strength_fact_text(day, slot):
    """強みを「{栄養素}が3品の中でいちばん{多い/少ない}（{値}）」の形で返す。なければ None。"""
    rule = _menu_strength_key(day, slot)
    if rule is None:
        return None
    label, value = menu_strength(day, slot)
    return label + "が3品の中でいちばん" + ("多い" if rule[2] else "少ない") + "（" + value + "）"


def point_instruction(day, slot):
    """おすすめポイントの書き方の指示。サーバで計算した強みを事実として渡し、それ以外の比較を禁じる。"""
    fact = strength_fact_text(day, slot)
    if fact is None:
        return POINT_NO_STRENGTH_INSTRUCTION
    return (
        "このメニューの確かな強みは『" + fact + "』ことです。"
        "おすすめポイントは必ずこの強みについて1文で書いてください。"
        "他の栄養素について、他の品と比べる表現（『〜も控えめ』『〜も一番』など）は書かないでください。"
    )


def best_point_fallback(day, slot):
    """生成できなかったときのおすすめポイントを、栄養素の比較から機械的に作る。
    タンパク質が最大 → 塩分が最小 → カロリーが最小 の順で、最初に当てはまる強みを言う。
    """
    rule = _menu_strength_key(day, slot)
    if rule is None:
        return POINT_FALLBACK_BALANCE
    me = meal_nutrients(day, slot)
    key = rule[0]
    if key == "protein":
        return f"タンパク質が {format_number(me['protein'])}g で、3品の中でいちばん多いのよ。力がつくよ！"
    if key == "salt":
        return f"塩分が {format_number(me['salt'])}g で、3品の中でいちばん控えめなのよ。健康にもいいよ。"
    return f"カロリーが {format_number(me['kcal'])}kcal で、3品の中でいちばん軽いのよ。"


# おすすめポイント (2行目) の書き方の指示。/api/mood の日付モードと /api/point で共用。
# 強みはサーバで計算して point_instruction() で事実として渡す (LLM に比較させると事実と違う比較を書くため)
POINT_NO_STRENGTH_INSTRUCTION = "他の品と比べる表現は使わず、メニューの魅力そのものを1文で書いてください。"
# 強みがないときの出力例 (比較表現の例を見せると、それを真似て事実と違う比較を書きやすいため)
POINT_EXAMPLE_NO_STRENGTH = "ふわふわの卵がやさしい味わいなのよ。"


def build_day_mood_prompt(mood_key, day, slot=None, stock=None):
    """日付モードの /api/mood 用に、2行 (声かけ / おすすめポイント) を出させるプロンプトを組み立てる。
    slot が None なら、その日の A/B/C から気分にいちばん合う1品を選ばせる。
    slot があれば (残食デモのシナリオ)、そのメニューが多めに残っている前提でそれをすすめさせる。
    stock: 本体の残数 ({slot: 項目}。無ければ従来どおり)。あれば、名前のうしろに残数を添え、売り切れを避け、残数の多い品を優先させる。
    """
    stock = stock or {}
    mood = MOODS[mood_key]
    # 出力例はその日のメニューとは無関係な固定メニューで書く (そのまま写されても混同しないように)
    example = MOOD_EXAMPLES[DAY_MOOD_EXAMPLE_ID]
    head = (
        PERSONA
        + "\nお客さんがタブレットで今日の気分を選びました。\n"
        + "お客さんの気分: " + mood["desc"] + "\n"
        + "今日のメニュー (3品) と栄養素:\n"
        + nutrient_menu_lines(day, stock)
        + live.stock_rules_text(stock)
    )
    if slot is None:
        # どの品が選ばれるかは生成するまで分からないので、3品それぞれの強みを事実として並べる
        facts = ""
        for s in MENU_SLOTS:
            fact = strength_fact_text(day, s)
            facts += ("- " + day_meal(day, s)["name"] + ": "
                      + ("確かな強みは『" + fact + "』こと" if fact else "3品と比べた強みはなし") + "\n")
        task = (
            "\nこの3品の中から、お客さんの気分にいちばん合うメニューを1つだけ選んでおすすめしてください。\n"
            + "各メニューの栄養面の事実 (サーバで計算済み):\n" + facts
            + "次の形式で、ちょうど2行だけ出力してください。ほかの行は書かないでください。\n"
            + "1行目: お客さんへの声かけ。選んだメニューの名前を、上のとおり正確に必ず入れる。1〜2文。\n"
        )
        point_rule = (
            "選んだメニューのおすすめポイントを1文で書く。上の「確かな強み」があるメニューなら必ずその強みについて書き、"
            "他の栄養素について、他の品と比べる表現（『〜も控えめ』『〜も一番』など）は書かないこと。"
            "強みがないメニューなら、他の品と比べる表現は使わず、メニューの魅力そのものを書くこと。"
        )
    else:
        name = day_meal(day, slot)["name"]
        task = (
            "\nいま「" + name + "」が多めに残っているので、お客さんにこのメニューをおすすめしてください。\n"
            + "(残っていることはお客さんには言わないでください。)\n"
            + "次の形式で、ちょうど2行だけ出力してください。ほかの行は書かないでください。\n"
            + "1行目: お客さんへの声かけ。「" + name + "」という名前を必ず入れる。1〜2文。\n"
        )
        point_rule = point_instruction(day, slot)
    return (
        head + task
        + "2行目: " + point_rule + "\n"
        + "行の先頭に「1行目:」などの見出しや番号は書かないでください。\n"
        + "日本語だけで書くこと。英語は使わないでください。\n"
        + "おいしそうに聞こえるよう、メニューに合う擬音語を使ってもかまいません ("
        + ONOMATOPOEIA_NOTE + ")\n"
        + onomatopoeia_guide() + "\n"
        + "擬音語の例に出てくる食べ物は、ただの例です。今日のメニューにない食べ物の名前は言わないでください。\n"
        + "\n出力例 (これは別のメニューの例です。そのまま写さないでください):\n"
        + example[0] + "\n"
        + (POINT_EXAMPLE if slot is None or menu_strength(day, slot) else POINT_EXAMPLE_NO_STRENGTH) + "\n"
    )


def build_point_prompt(day, slot):
    """/api/point 用に、対象メニューのおすすめポイント1文を出させるプロンプトを組み立てる。"""
    name = day_meal(day, slot)["name"]
    return (
        PERSONA
        + "\n今日のメニュー (3品) と栄養素:\n"
        + nutrient_menu_lines(day)
        + "\nこの中の「" + name + "」をお客さんにおすすめします。\n"
        + "おすすめポイントを1文だけ書いてください。\n"
        + "- " + point_instruction(day, slot) + "\n"
        + "- 日本語だけで書くこと。英語は使わない。\n"
        + "- 1行だけ書き、見出しや番号は付けない。\n"
        + "\n出力例 (これは例です。そのまま写さないでください):\n"
        + (POINT_EXAMPLE if menu_strength(day, slot) else POINT_EXAMPLE_NO_STRENGTH) + "\n"
        + "\nのこさへんの返答:"
    )


def generate_point(day, slot):
    """対象スロットのおすすめポイント1文を生成する。(文, 所要ミリ秒) を返す。
    空・プレースホルダ入り・日本語でないなら1回だけ生成し直し、それでも駄目なら best_point_fallback。
    """
    if WAV_ONLY:
        return best_point_fallback(day, slot), 0
    prompt = build_point_prompt(day, slot)
    llm_ms = 0
    for attempt in range(2):
        try:
            raw, ms = ollama_generate_prompt(prompt)
            llm_ms += ms
        except Exception as e:
            log(f"point: ollama failed: {describe_error(e)}")
            break
        lines = [clean_reply(LINE_LABEL_RE.sub("", clean_reply(ln))) for ln in raw.splitlines()]
        point = next((ln for ln in lines if ln), "")
        if point and not has_placeholder(point) and looks_japanese(point):
            return point, llm_ms
        log(f"point: unusable reply (attempt {attempt + 1}): {raw!r}")
    log("point: using fallback text")
    return best_point_fallback(day, slot), llm_ms


def detect_menu_slot(say, day):
    """声かけの文に含まれるメニュー名からスロット (A/B/C) を決める。
    複数含まれる場合は名前の長い方を優先し、どれも含まれなければ "A"。
    """
    hits = [slot for slot in MENU_SLOTS if day_meal(day, slot)["name"] in say]
    if not hits:
        return "A"
    return max(hits, key=lambda slot: len(day_meal(day, slot)["name"]))


def has_placeholder(text):
    """gemma2:2b が時々出す「〇〇」のようなプレースホルダを含むか。"""
    return any(ch in text for ch in PLACEHOLDER_CHARS)


# ひらがな・カタカナ (長音「ー」を含む) の1文字
KANA_RE = re.compile(r"[ぁ-ゟ゠-ヿ]")
# 3文字以上の英字の連なり (英単語)。全角英字も対象にする
ENGLISH_WORD_RE = re.compile(r"[A-Za-zＡ-Ｚａ-ｚ]{3,}")


def looks_japanese(text):
    """日本語の文として使えるか。
    ひらがな/カタカナを1文字以上含み、かつ英単語 (3文字以上の英字の連なり) を含まなければ True。
    gemma2:2b が時々「yummy!」のような英語を混ぜるので、それを弾くために使う。
    """
    if not text:
        return False
    return bool(KANA_RE.search(text)) and not ENGLISH_WORD_RE.search(text)


def parse_two_lines(text):
    """返答を行に分割し、空行を除いた先頭2行を (say, reason) で返す。満たなければ None。"""
    lines = [clean_reply(ln) for ln in (text or "").splitlines()]
    # 指示に反して「1行目:」「2.」等の見出しが付くことがあるので取り除く
    lines = [clean_reply(LINE_LABEL_RE.sub("", ln)) for ln in lines]
    lines = [clean_reply(LINE_HEADING_RE.sub("", ln)) for ln in lines]
    lines = [ln for ln in lines if ln]
    if len(lines) < 2:
        return None
    return lines[0], lines[1]


def clean_reply(text):
    """返答テキストの前後の空白・引用符を取り除き、絵文字を除去する (TTS で読めないため)。"""
    if not text:
        return ""
    quotes = "\"'「」『』“”‘’`"
    s = text.strip()
    # 引用符と空白が交互に残っている場合もあるので、変化がなくなるまで繰り返す
    prev = None
    while prev != s:
        prev = s
        s = s.strip().strip(quotes).strip()
    # 絵文字・記号類 (絵文字ブロックと Dingbats 等) を取り除く
    s = "".join(
        ch for ch in s
        if not (0x1F000 <= ord(ch) <= 0x1FAFF or 0x2600 <= ord(ch) <= 0x27BF or ord(ch) == 0xFE0F)
    )
    return s.strip()


def post_json(url, payload, timeout):
    """JSON を POST し、レスポンスを dict で返す。接続失敗等は例外を投げる。"""
    data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    req = urllib.request.Request(
        url,
        data=data,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        body = resp.read()
    if not body:
        return {}
    try:
        return json.loads(body.decode("utf-8"))
    except ValueError:
        return {"raw": body.decode("utf-8", errors="replace")}


def bridge_speak(text):
    """voice_bridge に固定文の発声を依頼する。"""
    return post_json(
        BRIDGE_BASE + "/speak",
        {"text": text, "generate": False},
        BRIDGE_TIMEOUT,
    )


def bridge_post(path, payload):
    """voice_bridge の path へ JSON を POST し、応答を dict で返す。接続失敗等は例外。"""
    return post_json(BRIDGE_BASE + path, payload, BRIDGE_TIMEOUT)


def bridge_get(path):
    """voice_bridge の path を GET し、応答を dict で返す。接続失敗等は例外。"""
    with urllib.request.urlopen(BRIDGE_BASE + path, timeout=BRIDGE_TIMEOUT) as resp:
        body = resp.read()
    obj = json.loads(body.decode("utf-8")) if body else {}
    return obj if isinstance(obj, dict) else {}


# ---- 事前合成アナウンス (/api/prepare, /api/play, /api/playback) ----
# 最後に /api/prepare で合成を頼んだ文 (/api/prepare/status の判定に使う)
_prepared = {"texts": []}
# 最後に /api/play で鳴らした文が鳴り終わる見積もり時刻 (time.monotonic())。/api/stop で 0 に戻す
_announce_est = {"until": 0.0}
_announce_lock = threading.Lock()

# /announce_prepare の items の各要素を「できた」「失敗」と読むための値
# (announce_engine.py の PrepareWorker.status() の形に依存しないよう、ありそうなキー・値を広く見る)
PREPARE_READY_VALUES = {"cached", "ready", "done", "ok", "exists", "saved", "complete", "completed"}
PREPARE_FAILED_VALUES = {"failed", "error"}


def slot_menu_names(date):
    """date の日の A/B/C のメニュー名を {"A":.., "B":.., "C":..} で返す。
    date が None なら日付なしモードの固定メニュー (MEALS)。日が見つからなければ None。
    """
    if date is None:
        return {slot: MEALS[mid]["name"] for slot, mid in DEFAULT_SLOT_MEALS.items()}
    day = find_menu_day(load_menu(), date)
    if day is None:
        return None
    return {slot: day_meal(day, slot)["name"] for slot in MENU_SLOTS}


def announce_texts(names):
    """7つの固定アナウンス文を {"A","B","C","greeting","thanks","tap","intro"} で返す。"""
    texts = {slot: RECOMMEND_TEXT.format(name=names[slot]) for slot in MENU_SLOTS}
    texts["greeting"] = GREETING_TEXT
    texts["thanks"] = THANKS_TEXT
    texts["tap"] = TAP_TEXT
    texts["intro"] = INTRO_TEXT
    return texts


def chatter_meals(date):
    """date の日の A/B/C を {slot: {"name", "detail"}} で返す (None なら日付なしモードの MEALS)。日が無ければ None。"""
    if date is None:
        return {slot: dict(MEALS[mid]) for slot, mid in DEFAULT_SLOT_MEALS.items()}
    day = find_menu_day(load_menu(), date)
    if day is None:
        return None
    return {slot: day_meal(day, slot) for slot in MENU_SLOTS}


def _prepare_item_status(item):
    """/announce_prepare の items の1要素を "ready" / "failed" / "pending" に読む。"""
    if isinstance(item, str):
        value = item
    elif isinstance(item, dict):
        for key in ("cached", "ready", "done", "exists"):
            if item.get(key) is True:
                return "ready"
        if item.get("failed") is True or item.get("error"):
            return "failed"
        value = item.get("state") or item.get("status") or ""
    else:
        return "pending"
    value = str(value).strip().lower()
    if value in PREPARE_READY_VALUES:
        return "ready"
    if value in PREPARE_FAILED_VALUES:
        return "failed"
    return "pending"


def prepare_ready(items, texts):
    """要求した文がすべて「できた」(または失敗で確定した) なら True。
    items は /announce_prepare(start=false) の items (リストまたは文→状態の dict)。
    失敗で確定した文も待ち続けても無駄なので ready に含める (その文は無音になるだけ)。
    """
    if isinstance(items, dict):
        items = [items.get(t) for t in texts]
    if not isinstance(items, list) or not texts or len(items) < len(texts):
        return False
    return all(_prepare_item_status(it) in ("ready", "failed") for it in items)


def announce_state_busy(state):
    """/announce_state の内容から、アナウンスを再生中 (または鳴らす待ちがある) かを推定する。
    announce_engine.py の state() の形に依存しないよう、ありそうなキーを広く見る (prepare は見ない)。
    """
    if not isinstance(state, dict):
        return False
    for key in ("playing", "busy", "speaking", "now_playing"):
        if state.get(key):
            return True
    for key in ("queue_length", "queued", "once_queue", "once_pending", "pending_once"):
        v = state.get(key)
        if isinstance(v, bool):
            continue
        if (isinstance(v, (int, float)) and v > 0) or (isinstance(v, (list, dict)) and v):
            return True
    return False


def mark_announce_started(text, queued=False):
    """/api/play で鳴らした文の鳴り終わりの見積もりを記録する。
    queued=True は「いま鳴っている (はずの) アナウンスの後ろに並んだ」文: 見積もりの終わりから数える。"""
    with _announce_lock:
        now = time.monotonic()
        start = max(now, _announce_est["until"]) if queued else now
        _announce_est["until"] = start + ANNOUNCE_LEAD_SEC + ANNOUNCE_SEC_PER_CHAR * len(text)


def announce_estimated_remaining():
    """/api/play などで鳴らしたアナウンスが鳴り終わるまでの見積もり (秒、0 以上)。"""
    with _announce_lock:
        return max(0.0, _announce_est["until"] - time.monotonic())


def announce_estimated_busy():
    with _announce_lock:
        return time.monotonic() < _announce_est["until"]


def clear_announce_estimate():
    with _announce_lock:
        _announce_est["until"] = 0.0


# ---- プール・固定文を事前合成 wav で鳴らす (/announce) [2026-12-11 全音声化で追加] ----
# voice_bridge のアナウンスは1本のワーカーが順番に鳴らす (重ならない)。urgent=true は発話 (/speak) の待ちを無視するだけで、
# 先に並んだアナウンス (気分ボタンの待ち文など) を追い越したり止めたりはしない。cached_only=false なので、
# 事前合成の wav が無い文はその場で合成して鳴る (音が欠けない)。
def announce_line(once_id, text):
    """text を /announce で1回鳴らすよう頼む。受付の成否を (ok, muted) で返す (例外は投げない)。"""
    try:
        res = bridge_post("/announce", {"id": once_id, "text": text, "cached_only": False, "urgent": True})
    except Exception as e:
        log(f"announce: id={once_id} failed: {describe_error(e)}")
        return False, False
    muted = isinstance(res, dict) and res.get("muted") is True
    if not muted:
        mark_announce_started(text, queued=True)
    return True, muted


def wait_announce_quiet(max_sec=ANNOUNCE_QUIET_WAIT_MAX_SEC):
    """/speak で鳴らす前に、見積もり上のアナウンス (待ち文など) が鳴り終わるまで待つ (最大 max_sec 秒)。待った秒数を返す。"""
    wait = min(max_sec, announce_estimated_remaining())
    if wait > 0:
        time.sleep(wait)
    return wait


# /api/chatter が返した固定文 (プール・固定フォールバック)。/api/say でこの文が来たら /announce で鳴らす
# (LLM で生成した文は従来どおり /speak。アナウンスのキャッシュを生成文で埋めないため)
_fixed_chatter = collections.deque(maxlen=32)
_fixed_chatter_lock = threading.Lock()


def remember_fixed_chatter(text):
    with _fixed_chatter_lock:
        if text not in _fixed_chatter:
            _fixed_chatter.append(text)


def is_fixed_chatter(text):
    with _fixed_chatter_lock:
        return text in _fixed_chatter


def ollama_generate(user_text):
    """Ollama で返答を生成する。(返答テキスト, 所要ミリ秒) を返す。"""
    return ollama_generate_prompt(build_prompt(user_text))


def ollama_generate_prompt(prompt, num_predict=80):
    """組み立て済みプロンプトで Ollama を呼ぶ。(返答テキスト, 所要ミリ秒) を返す。"""
    payload = {
        "model": OLLAMA_MODEL,
        "prompt": prompt,
        "stream": False,
        "options": {"num_predict": num_predict, "temperature": 0.5},
    }
    t0 = time.monotonic()
    result = post_json(OLLAMA_URL, payload, OLLAMA_TIMEOUT)
    llm_ms = int((time.monotonic() - t0) * 1000)
    return result.get("response", "") if isinstance(result, dict) else "", llm_ms


def describe_error(e):
    """例外を短いエラー文字列にする。"""
    if isinstance(e, urllib.error.HTTPError):
        return f"HTTP {e.code} {e.reason}"
    if isinstance(e, urllib.error.URLError):
        return f"connection failed: {e.reason}"
    return f"{type(e).__name__}: {e}"


def ollama_root(url):
    """OLLAMA_URL (.../api/generate) から http://host:port の部分だけを取り出す。"""
    parts = urlsplit(url)
    return f"{parts.scheme}://{parts.netloc}"


def probe_url(url):
    """url に GET して、サーバが応答すれば True (HTTPエラーでも応答はあるので True)。接続失敗・タイムアウトは False。"""
    try:
        with urllib.request.urlopen(url, timeout=INFO_PROBE_TIMEOUT):
            return True
    except urllib.error.HTTPError:
        return True
    except Exception:
        return False


class TalkHandler(BaseHTTPRequestHandler):
    server_version = "TalkServer/1.0"

    # 既定のアクセスログ (stderr) ではなく標準出力へ出す
    def log_message(self, fmt, *args):
        log(f"{self.client_address[0]} {fmt % args}")

    # ---- 応答ヘルパ ----
    def _send_json(self, status, obj):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _send_raw(self, status, body, content_type):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _path(self):
        # クエリ文字列は無視する
        return self.path.split("?", 1)[0]

    # ---- GET ----
    def do_GET(self):
        path = self._path()
        if path in ("/", "/index.html"):
            self._serve_index()
        elif path in ("/mood", "/mood.html"):
            self._serve_mood()
        elif path in ("/start", "/start.html"):
            self._serve_start()
        elif path == "/api/menu":
            self._serve_menu()
        elif path == "/api/live_menu":
            self._handle_live_menu()
        elif path == "/live_stock.js":
            self._serve_live_stock_js()
        elif path == "/api/status":
            self._relay_status()
        elif path == "/api/info":
            self._handle_info()
        elif path == "/api/scenario":
            self._send_json(200, dict(ok=True, **scenario_status()))
        elif path == "/api/prepare/status":
            self._handle_prepare_status()
        elif path == "/api/playback":
            self._handle_playback()
        else:
            self._send_json(404, {"error": "not found"})

    def _serve_index(self):
        try:
            with open(INDEX_PATH, "rb") as f:
                body = f.read()
        except OSError as e:
            log(f"index.html read failed: {e}")
            self._send_json(500, {"error": "index.html not found"})
            return
        self._send_raw(200, body, "text/html; charset=utf-8")

    def _serve_mood(self):
        try:
            with open(MOOD_PATH, "rb") as f:
                body = f.read()
        except OSError as e:
            log(f"mood.html read failed: {e}")
            self._send_json(500, {"error": "mood.html not found"})
            return
        if live.MENU_SOURCE_URL:
            # 本体と同期しているときだけ、残数の表示 (live_stock.js) を足す。mood.html のファイル自体は変えない
            tag = b'<script src="/live_stock.js"></script>'
            body = body.replace(b"</body>", tag + b"</body>", 1) if b"</body>" in body else body + tag
        self._send_raw(200, body, "text/html; charset=utf-8")

    def _serve_live_stock_js(self):
        try:
            with open(LIVE_STOCK_JS_PATH, "rb") as f:
                body = f.read()
        except OSError as e:
            log(f"live_stock.js read failed: {e}")
            self._send_json(404, {"error": "not found"})
            return
        self._send_raw(200, body, "application/javascript; charset=utf-8")

    def _handle_live_menu(self):
        """GET /api/live_menu[?date=YYYY-MM-DD]: 本体のメニュー・残数の同期の状態と、3品(A/B/C)への対応。気分の画面が残数を出すのに使う。
        使えないとき (未設定・取得失敗・古い) は match が空で、残数の話はしない。副作用なし (本体の読み取りはTTLで使い回す)。"""
        date = None
        q = self.path.split("?", 1)[1] if "?" in self.path else ""
        for part in q.split("&"):
            if part.startswith("date="):
                date = unquote(part[5:])[:20]
        if date:
            day = find_menu_day(load_menu(), date)
            names = {s: day_meal(day, s)["name"] for s in MENU_SLOTS} if day else {}
        else:
            names = {s: MEALS[mid]["name"] for s, mid in DEFAULT_SLOT_MEALS.items()}
        stock = live.match_live_stock(names) if names else {}
        items = [{"name": it["name"], "remaining": it["remaining"], "state": it["state"], "label": it["label"]}
                 for it in sorted(live.live_menu_items(refresh=False), key=live._stock_order)]
        self._send_json(200, {"ok": True, "enabled": bool(live.MENU_SOURCE_URL), "match": live.stock_public(stock),
                              "items": items, "menu_sync": live.menu_sync_status(refresh=False)})

    def _serve_start(self):
        try:
            with open(START_PATH, "rb") as f:
                body = f.read()
        except OSError as e:
            log(f"start.html read failed: {e}")
            self._send_json(500, {"error": "start.html not found"})
            return
        self._send_raw(200, body, "text/html; charset=utf-8")

    def _serve_menu(self):
        """menu.json の内容をそのまま返す (リクエストのたびに読み直す)。"""
        menu = load_menu()
        if menu is None:
            self._send_json(500, {"error": "menu.json could not be read"})
            return
        self._send_json(200, menu)

    def _relay_status(self):
        """voice_bridge の /status をそのまま中継する。"""
        try:
            with urllib.request.urlopen(
                BRIDGE_BASE + "/status", timeout=BRIDGE_TIMEOUT
            ) as resp:
                body = resp.read()
                status = resp.status
        except urllib.error.HTTPError as e:
            # bridge は応答したがエラー: 本文があればそのまま返す
            body = e.read() or json.dumps({"error": describe_error(e)}).encode("utf-8")
            self._send_raw(e.code, body, "application/json; charset=utf-8")
            return
        except Exception as e:
            log(f"bridge status failed: {describe_error(e)}")
            self._send_json(502, {"error": f"voice_bridge unreachable: {describe_error(e)}"})
            return
        # 本体との同期の状態を足す (bridge の応答が JSON のオブジェクトのときだけ。足すだけで、ほかの項目は変えない)
        try:
            obj = json.loads(body.decode("utf-8"))
            if isinstance(obj, dict):
                obj["menu_sync"] = live.menu_sync_status()
                body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        except ValueError:
            pass
        self._send_raw(status, body, "application/json; charset=utf-8")

    # ---- POST ----
    def do_POST(self):
        path = self._path()
        if path == "/api/accept":
            self._handle_accept()
            return
        if path in ACCEPT_GATED_POST and not _accept["enabled"]:
            log(f"{path}: rejected (accept disabled)")
            self._send_json(503, {"ok": False, "error": "accept_disabled", "message": "受付を停止中です"})
            return
        if path == "/api/talk":
            self._handle_talk()
        elif path == "/api/mood":
            self._handle_mood()
        elif path == "/api/decide":
            self._handle_decide()
        elif path == "/api/scenario":
            self._handle_scenario()
        elif path == "/api/nudge":
            self._handle_nudge()
        elif path == "/api/point":
            self._handle_point()
        elif path == "/api/prepare":
            self._handle_prepare()
        elif path == "/api/play":
            self._handle_play()
        elif path == "/api/stop":
            self._handle_stop()
        elif path == "/api/discard":
            self._handle_discard()
        elif path == "/api/chatter":
            self._handle_chatter()
        elif path == "/api/say":
            self._handle_say()
        else:
            self._send_json(404, {"error": "not found"})

    def _read_json(self):
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            length = 0
        if length <= 0 or length > MAX_BODY:
            return None
        raw = self.rfile.read(length)
        try:
            obj = json.loads(raw.decode("utf-8"))
        except (ValueError, UnicodeDecodeError):
            return None
        return obj if isinstance(obj, dict) else None

    def _handle_talk(self):
        req = self._read_json()
        if req is None:
            self._send_json(400, {"ok": False, "error": "invalid JSON body"})
            return

        text = req.get("text")
        if not isinstance(text, str) or not text.strip():
            self._send_json(400, {"ok": False, "error": "text is required"})
            return
        text = text.strip()[:MAX_TEXT]
        greeting = req.get("greeting", True)
        greeting = True if greeting is None else bool(greeting)

        log(f"talk: user={text!r} greeting={greeting}")
        if WAV_ONLY:
            # wav専用版では自由会話のAI生成をしない。固定のフォールバック文だけ鳴らす。
            try:
                bridge_speak(FALLBACK_REPLY)
            except Exception as e:
                log(f"reply speak failed: {describe_error(e)}")
                self._send_json(502, {"ok": False, "error": f"voice_bridge: {describe_error(e)}"})
                return
            self._send_json(200, {"ok": True, "reply": FALLBACK_REPLY, "llm_ms": 0})
            return

        # 1. 時間稼ぎの固定文発声 (失敗しても続行)
        if greeting:
            try:
                bridge_speak(TALK_GREETING_TEXT)
            except Exception as e:
                log(f"greeting speak failed (continuing): {describe_error(e)}")

        # 2. Ollama で返答を生成
        try:
            raw_reply, llm_ms = ollama_generate(text)
        except Exception as e:
            log(f"ollama failed: {describe_error(e)}")
            self._send_json(502, {"ok": False, "error": f"ollama: {describe_error(e)}"})
            return

        # 3. 整形 (空ならフォールバック文)。
        #    gemma2:2b は時々「〇〇」のようなプレースホルダを出すので、その場合は1回だけ生成し直す。
        reply = clean_reply(raw_reply)
        if reply and any(ch in reply for ch in "○〇"):
            log(f"talk: placeholder in reply, retrying: {reply!r}")
            try:
                raw_reply2, llm_ms2 = ollama_generate(text)
                llm_ms += llm_ms2
                reply2 = clean_reply(raw_reply2)
                if reply2 and not any(ch in reply2 for ch in "○〇"):
                    reply = reply2
                else:
                    reply = FALLBACK_REPLY
            except Exception as e:
                log(f"ollama retry failed: {describe_error(e)}")
                reply = FALLBACK_REPLY
        reply = reply or FALLBACK_REPLY
        log(f"talk: reply={reply!r} llm_ms={llm_ms}")

        # 4. ロボットに発声させる
        try:
            bridge_speak(reply)
        except Exception as e:
            log(f"reply speak failed: {describe_error(e)}")
            self._send_json(502, {"ok": False, "error": f"voice_bridge: {describe_error(e)}"})
            return

        # 5. 結果を返す
        self._send_json(200, {"ok": True, "reply": reply, "llm_ms": llm_ms})

    def _speak_ok(self, text, tag, announce_id=None, after_announce=False):
        """発声を依頼し、成否を bool で返す (失敗しても例外は投げない)。
        announce_id を渡すと /announce (事前合成 wav、無ければその場で合成) で鳴らし、受付の成否を返す。
        after_announce=True は /speak の前に、待ち文などのアナウンスが鳴り終わるまで待つ (重ならないように)。"""
        if announce_id is not None:
            ok, muted = announce_line(announce_id, text)
            log(f"{tag}: audio=announce id={announce_id} ok={ok} muted={muted}")
            return ok
        if after_announce:
            waited = wait_announce_quiet()
            if waited:
                log(f"{tag}: waited {waited:.1f}s for announce before speak")
        try:
            bridge_speak(text)
            log(f"{tag}: audio=speak")
            return True
        except Exception as e:
            log(f"{tag}: speak failed (continuing): {describe_error(e)}")
            return False

    def _handle_mood(self):
        req = self._read_json()
        if req is None:
            self._send_json(400, {"ok": False, "error": "invalid JSON body"})
            return
        key = req.get("mood")
        if not isinstance(key, str) or key not in MOODS:
            self._send_json(400, {"ok": False, "error": "mood must be one of: " + ", ".join(MOODS)})
            return
        mood = MOODS[key]

        # 任意の date があれば日付モード (その日の A/B/C から選ばせる)
        date = req.get("date")
        if date is not None:
            self._handle_mood_day(key, date)
            return
        # 本体の残数 (使えるときだけ。使えなければ {} で、従来と同じ動き)。売り切れなら別の品に替える
        stock = live.match_live_stock({s: MEALS[mid]["name"] for s, mid in DEFAULT_SLOT_MEALS.items()})
        slot_of = {mid: s for s, mid in DEFAULT_SLOT_MEALS.items()}
        meal_id = DEFAULT_SLOT_MEALS[live.pick_slot(stock, slot_of[mood["meal"]])] if stock else mood["meal"]
        log(f"mood: mood={key} meal={meal_id} stock={sorted(stock)}")

        # プールが使えれば即答 (MOOD_POOL=0 またはプールが無ければ従来どおり生成)
        pooled = pool_mood_reply(key, MEALS[meal_id]["name"]) if MOOD_POOL else None
        parsed = None
        if pooled:
            say, reason = pooled
            if reason is None:
                reason = mood["reason"] if meal_id == mood["meal"] else "今日のおすすめよ。"
            llm_ms = 0
        else:
            # 生成 → 2行パース。駄目なら1回だけ生成し直し、それでも駄目なら固定文。LLM_OFF=1 なら生成せず固定文。
            sold = live.soldout_names(stock)
            parsed, llm_ms = (None, 0) if LLM_OFF else self._generate_two_lines(
                build_mood_prompt(key, meal_id, stock),
                extra_check=(lambda p: not any(n in p[0] for n in sold)) if sold else None,
            )
            if parsed:
                say, reason = parsed
            elif meal_id != mood["meal"]:
                say, reason = f"{MEALS[meal_id]['name']}はいかがかしら？", "今日のおすすめよ。"
                log("mood: using fallback text (alternative meal)")
            else:
                say, reason = mood["say"], mood["reason"]
                log("mood: using fallback text")
        generated = not pooled and bool(parsed)  # LLM の生成文だけ /speak。プール・固定文は事前合成 wav (/announce)
        log(f"mood: say={say!r} reason={reason!r} llm_ms={llm_ms} pool={int(bool(pooled))} llm_off={int(LLM_OFF)}")

        speak_ok = self._speak_ok(say, "mood", announce_id=None if generated else MOOD_REPLY_ANNOUNCE_ID,
                                  after_announce=generated)
        res = {"ok": True, "say": say, "reason": reason, "meal": meal_id, "llm_ms": llm_ms, "speak_ok": speak_ok}
        if stock:
            res["stock"] = live.stock_public(stock)
        self._send_json(200, res)

    def _load_day_or_error(self, date):
        """date の日を menu.json から引く。駄目ならエラー応答を返して None。"""
        menu = load_menu()
        if menu is None:
            self._send_json(500, {"ok": False, "error": "menu.json could not be read"})
            return None
        day = find_menu_day(menu, date)
        if day is None:
            self._send_json(400, {"ok": False, "error": "date not found in menu: " + str(date)[:40]})
            return None
        return day

    def _handle_mood_day(self, key, date):
        """日付モードの /api/mood: 声かけ (1行目) と、栄養素の比較にもとづくおすすめポイント (2行目)。
        残食デモのシナリオでおすすめスロットが決まっていればその品に固定し、
        そうでなければ (シナリオなし・偏りなしフェーズ) その日の A/B/C から気分に合う1品を選ばせる。
        """
        day = self._load_day_or_error(date)
        if day is None:
            return
        fixed = current_scenario_slot()
        # 本体の残数 (使えるときだけ。使えなければ {} で、従来と同じ動き)。売り切れの品はシナリオの固定からも外す
        stock = live.match_live_stock({s: day_meal(day, s)["name"] for s in MENU_SLOTS})
        if fixed is not None and stock.get(fixed, {}).get("state") == "soldout":
            log(f"mood: scenario slot {fixed} is sold out; choosing freely")
            fixed = None
        sold = live.soldout_names(stock)
        log(f"mood: mood={key} date={date} scenario_slot={fixed} stock={sorted(stock)}")

        # プールが使えれば即答。スロットを先に決めてから、その品の名前と強みで文を作る
        pooled = None
        if MOOD_POOL:
            slot = pool_day_slot(key, fixed, stock)
            pooled = pool_day_mood_reply(key, day, slot)
        parsed = None
        if pooled:
            say, point = pooled
            llm_ms = 0
        else:
            if fixed is not None:
                # 声かけに対象メニューの名前が入っていない返答は使えない返答として扱う
                fixed_name = day_meal(day, fixed)["name"]
                extra_check = lambda p: fixed_name in p[0] and not any(n in p[0] for n in sold)
            else:
                # 声かけにその日のメニュー名が1つも含まれない返答は使えない返答として扱う
                # (出力例の固定メニュー名を写してしまうと、発声と画面のおすすめが食い違うため)
                # 売り切れの品の名前が入った返答も使えない (売り切れをすすめない)
                extra_check = lambda p: any(
                    day_meal(day, slot)["name"] in p[0] for slot in MENU_SLOTS
                ) and not any(n in p[0] for n in sold)
            parsed, llm_ms = (None, 0) if LLM_OFF else self._generate_two_lines(
                build_day_mood_prompt(key, day, fixed, stock), extra_check=extra_check,
            )
            if parsed:
                say, point = parsed
                slot = fixed if fixed is not None else detect_menu_slot(say, day)
            else:
                slot = fixed if fixed is not None else live.pick_slot(stock, "A")
                say = DAY_MOOD_FALLBACK_SAY.format(name=day_meal(day, slot)["name"])
                point = best_point_fallback(day, slot)
                log("mood: using fallback text")
        generated = not pooled and bool(parsed)  # LLM の生成文だけ /speak。プール・固定文は事前合成 wav (/announce)
        log(f"mood: slot={slot} say={say!r} point={point!r} llm_ms={llm_ms} pool={int(bool(pooled))} "
            f"llm_off={int(LLM_OFF)}")

        speak_ok = self._speak_ok(say, "mood", announce_id=None if generated else MOOD_REPLY_ANNOUNCE_ID,
                                  after_announce=generated)
        # reason はページ側の互換のため、point と同じ文を入れる
        res = {
            "ok": True, "say": say, "reason": point, "point": point, "meal": slot, "date": date,
            "llm_ms": llm_ms, "speak_ok": speak_ok,
        }
        if stock:
            res["stock"] = live.stock_public(stock)
        self._send_json(200, res)

    def _generate_two_lines(self, prompt, extra_check=None):
        """生成 → 2行パース。駄目なら1回だけ生成し直す。
        (say, reason) または None と、合計の所要ミリ秒を返す。
        extra_check があれば、パース結果 (say, reason) への追加の検証として使う
        (日付モードで「その日のメニュー名が声かけに含まれているか」を見るため)。
        """
        llm_ms = 0
        parsed = None
        for attempt in range(2):
            try:
                raw, ms = ollama_generate_prompt(prompt, num_predict=160)
                llm_ms += ms
            except Exception as e:
                log(f"mood: ollama failed: {describe_error(e)}")
                break
            parsed = parse_two_lines(raw)
            # プレースホルダ入り、または英語混じり・日本語でない行があれば使えない返答とみなす
            if (parsed and not has_placeholder(parsed[0])
                    and looks_japanese(parsed[0]) and looks_japanese(parsed[1])
                    and (extra_check is None or extra_check(parsed))):
                break
            log(f"mood: unusable reply (attempt {attempt + 1}): {raw!r}")
            parsed = None
        return parsed, llm_ms

    def _handle_decide(self):
        """POST /api/decide: 選んだメニューを受け付けて、締めの固定文 THANKS_TEXT を返す (発声はしない)。"""
        req = self._read_json()
        if req is None:
            self._send_json(400, {"ok": False, "error": "invalid JSON body"})
            return
        meal_id = req.get("meal")
        date = req.get("date")
        if date is not None:
            # 日付モード: meal はスロット (A/B/C) で、名前はその日の menu.json から引く
            if not isinstance(meal_id, str) or meal_id not in MENU_SLOTS:
                self._send_json(400, {"ok": False, "error": "meal must be one of: " + ", ".join(MENU_SLOTS)})
                return
            day = self._load_day_or_error(date)
            if day is None:
                return
            meal = day_meal(day, meal_id)
            log(f"decide: date={date} meal={meal_id} ({meal['name']})")
        else:
            if not isinstance(meal_id, str) or meal_id not in MEALS:
                self._send_json(400, {"ok": False, "error": "meal must be one of: " + ", ".join(MEALS)})
                return
            meal = MEALS[meal_id]
            log(f"decide: meal={meal_id}")

        # 締めの一言は生成・発声しない。ページが THANKS_TEXT の事前合成 wav を /api/play で鳴らす
        self._send_json(200, {"ok": True, "text": THANKS_TEXT, "say": THANKS_TEXT})

    def _handle_scenario(self):
        """POST /api/scenario: {"scenario": 1|2|3} で開始、{"scenario": null} で解除。"""
        req = self._read_json()
        if req is None or "scenario" not in req:
            self._send_json(400, {"ok": False, "error": "scenario is required"})
            return
        scenario = req["scenario"]
        # bool は int の一種なので明示的に弾く
        if scenario is not None and (isinstance(scenario, bool) or scenario not in SCENARIOS):
            self._send_json(400, {
                "ok": False,
                "error": "scenario must be null or one of: " + ", ".join(str(k) for k in SCENARIOS),
            })
            return
        set_scenario(scenario)
        st = scenario_status()
        log(f"scenario: set {scenario} (slot={st['slot']}, phase_sec={st['phase_sec']})")
        self._send_json(200, {
            "ok": True, "scenario": st["scenario"], "slot": st["slot"], "phase_sec": st["phase_sec"],
        })

    def _handle_nudge(self):
        """POST /api/nudge: おすすめメニュー名で固定文を発声する (生成はしない)。"""
        req = self._read_json()
        if req is None:
            self._send_json(400, {"ok": False, "error": "invalid JSON body"})
            return
        name = req.get("name")
        if not isinstance(name, str) or not name.strip():
            self._send_json(400, {"ok": False, "error": "name is required"})
            return
        say = NUDGE_TEXT.format(name=name.strip()[:MAX_NAME])
        log(f"nudge: say={say!r}")
        speak_ok = self._speak_ok(say, "nudge")
        self._send_json(200, {"ok": True, "say": say, "speak_ok": speak_ok})

    def _handle_point(self):
        """POST /api/point: その日のスロットのおすすめポイント1文を返す (発声はしない)。"""
        req = self._read_json()
        if req is None:
            self._send_json(400, {"ok": False, "error": "invalid JSON body"})
            return
        slot = req.get("slot")
        if not isinstance(slot, str) or slot not in MENU_SLOTS:
            self._send_json(400, {"ok": False, "error": "slot must be one of: " + ", ".join(MENU_SLOTS)})
            return
        date = req.get("date")
        day = self._load_day_or_error(date)
        if day is None:
            return
        point, llm_ms = generate_point(day, slot)
        name = day_meal(day, slot)["name"]
        log(f"point: date={date} slot={slot} point={point!r} llm_ms={llm_ms}")
        self._send_json(200, {"ok": True, "point": point, "name": name, "slot": slot, "llm_ms": llm_ms})

    # ---- 事前合成アナウンス ----
    def _resolve_names_or_error(self, date):
        """date (None 可) の A/B/C のメニュー名を返す。駄目ならエラー応答を返して None。"""
        if date is not None and not isinstance(date, str):
            self._send_json(400, {"ok": False, "error": "date must be a string"})
            return None
        if date is not None and load_menu() is None:
            self._send_json(500, {"ok": False, "error": "menu.json could not be read"})
            return None
        names = slot_menu_names(date)
        if names is None:
            self._send_json(400, {"ok": False, "error": "date not found in menu: " + str(date)[:40]})
        return names

    def _handle_discard(self):
        """POST /api/discard: メニュー別のおすすめ wav を破棄する (挨拶・ありがとうは残す)。

        メニューは毎日変わるので使い回さず、次回 /api/prepare で必ず作り直させる。
        date があればその日の3件、無ければ全日分と日付なしモード分をまとめて破棄する。
        """
        req = self._read_json()
        if req is None:
            req = {}
        date = req.get("date")
        if date is not None:
            names = self._resolve_names_or_error(date)
            if names is None:
                return
            texts = [RECOMMEND_TEXT.format(name=names[slot]) for slot in MENU_SLOTS]
        else:
            found = set()
            menu = load_menu()
            if menu:
                for day in menu["days"]:
                    for slot in MENU_SLOTS:
                        try:
                            meal = day_meal(day, slot)
                        except Exception:
                            meal = None
                        if meal and meal.get("name"):
                            found.add(RECOMMEND_TEXT.format(name=meal["name"]))
            for slot in MENU_SLOTS:
                found.add(RECOMMEND_TEXT.format(name=slot_menu_names(None)[slot]))
            texts = sorted(found)
        try:
            res = bridge_post("/announce_discard", {"texts": texts})
        except Exception as e:
            log(f"discard: bridge failed: {describe_error(e)}")
            self._send_json(502, {"ok": False, "error": f"voice_bridge: {describe_error(e)}"})
            return
        dropped = res.get("dropped") if isinstance(res, dict) else None
        log(f"discard: date={date} texts={len(texts)} dropped={dropped}")
        self._send_json(200, {"ok": True, "dropped": dropped, "texts": len(texts)})

    def _handle_prepare(self):
        """POST /api/prepare {"date"?}: その日の7つの固定文と気分ボタンの待ち文 (計8つ) の wav を bridge に事前合成させる (待たない)。"""
        req = self._read_json()
        if req is None:
            req = {}  # 本文なし = 日付なしモード
        date = req.get("date")
        names = self._resolve_names_or_error(date)
        if names is None:
            return
        texts = announce_texts(names)
        # 待ち文は応答の texts には入れない (応答の形を変えない)。bridge の /announce_prepare は1回8文まで
        order = [texts["A"], texts["B"], texts["C"], texts["greeting"], texts["thanks"], texts["tap"],
                 texts["intro"], WAITING_TEXT]
        _prepared["texts"] = order
        try:
            bridge_post("/announce_prepare", {"texts": order, "start": True})
        except Exception as e:
            log(f"prepare: bridge failed: {describe_error(e)}")
            self._send_json(502, {"ok": False, "error": f"voice_bridge: {describe_error(e)}", "texts": texts})
            return
        log(f"prepare: date={date} texts={order}")
        self._send_json(200, {"ok": True, "texts": texts})

    def _handle_prepare_status(self):
        """GET /api/prepare/status: 最後に /api/prepare で頼んだ文がすべて合成済みか。
        ready は /announce_prepare (start=false) の文ごとの items で判定し、state には /announce_state をそのまま入れる。
        """
        texts = list(_prepared["texts"])
        if not texts:
            self._send_json(200, {"ready": False, "state": None, "error": "not prepared"})
            return
        state = None
        try:
            state = bridge_get("/announce_state?" + urlencode([("text", t) for t in texts]))
        except Exception as e:
            log(f"prepare status: announce_state failed: {describe_error(e)}")
        try:
            res = bridge_post("/announce_prepare", {"texts": texts, "start": False})
        except Exception as e:
            log(f"prepare status: bridge failed: {describe_error(e)}")
            self._send_json(502, {"ready": False, "state": state, "error": f"voice_bridge: {describe_error(e)}"})
            return
        items = res.get("items") if isinstance(res, dict) else None
        self._send_json(200, {"ready": prepare_ready(items, texts), "state": state, "items": items})

    def _handle_play(self):
        """POST /api/play {"kind": "greeting"|"thanks"|"tap"|"intro"|"waiting"|"recommend", "date"?, "slot"?}: 事前合成した wav を1回鳴らす。"""
        req = self._read_json()
        if req is None:
            self._send_json(400, {"ok": False, "error": "invalid JSON body"})
            return
        kind = req.get("kind")
        if kind == "greeting":
            text = GREETING_TEXT
        elif kind == "thanks":
            text = THANKS_TEXT
        elif kind == "tap":
            text = TAP_TEXT
        elif kind == "intro":
            text = INTRO_TEXT
        elif kind == "waiting":
            text = WAITING_TEXT
        elif kind == "recommend":
            date = req.get("date")
            slot = req.get("slot")
            if date is None and slot in DEFAULT_SLOT_MEALS.values():
                # 日付なしモードは固定メニューの id (salmon/soup/curry) も受け付ける
                slot = next(s for s, mid in DEFAULT_SLOT_MEALS.items() if mid == slot)
            if not isinstance(slot, str) or slot not in MENU_SLOTS:
                self._send_json(400, {"ok": False, "error": "slot must be one of: " + ", ".join(MENU_SLOTS)})
                return
            names = self._resolve_names_or_error(date)
            if names is None:
                return
            text = RECOMMEND_TEXT.format(name=names[slot])
        else:
            self._send_json(400, {"ok": False, "error": "kind must be one of: greeting, thanks, tap, intro, waiting, recommend"})
            return
        try:
            res = bridge_post("/announce", {
                "id": "mood_" + kind, "text": text, "cached_only": True, "urgent": True,
            })
        except Exception as e:
            log(f"play: bridge failed: {describe_error(e)}")
            self._send_json(502, {"ok": False, "error": f"voice_bridge: {describe_error(e)}", "text": text})
            return
        muted = isinstance(res, dict) and res.get("muted") is True
        if not muted:
            mark_announce_started(text)
        log(f"play: kind={kind} text={text!r} muted={muted}")
        self._send_json(200, {"ok": True, "text": text, "muted": muted})

    def _handle_chatter(self):
        """POST /api/chatter {"screen": "mood"|"meal", "date"?, "slot"?}: 待機中のひとりごとを1行生成して返す (発声はしない)。
        テーマは呼ぶたびにランダム。おすすめ誘導 (meal) はサーバ側のシナリオのスロットを使う
        (slot はログ用に受け取るだけ)。生成が使えなければ画面ごとの固定文からランダムに返す。
        """
        req = self._read_json()
        if req is None:
            self._send_json(400, {"ok": False, "error": "invalid JSON body"})
            return
        screen = req.get("screen")
        if screen not in CHATTER_FALLBACKS:
            self._send_json(400, {"ok": False, "error": "screen must be one of: mood, meal"})
            return
        date = req.get("date")
        if self._resolve_names_or_error(date) is None:
            return
        meals = chatter_meals(date)
        if screen == "mood":
            theme = random.choice(("taste", "hungry", "relax"))
        else:
            theme = random.choice(("unsure", "steer"))
        meal = None
        scenario_slot = None
        if theme == "steer":
            scenario_slot = current_scenario_slot()
            if scenario_slot is not None:
                meal = meals[scenario_slot]
            else:
                # シナリオなし: 迷うひとりごと、またはメニューの味の感想にする
                theme = random.choice(("unsure", "taste"))
        if theme == "taste":
            meal = meals[random.choice(MENU_SLOTS)]
        # プールが使えれば即答 (CHATTER_POOL=0 またはプールが無ければ従来どおり生成)
        text = pool_chatter_text(theme, meal) if CHATTER_POOL else None
        pooled = text is not None
        llm_ms = 0
        if not pooled and not LLM_OFF:
            try:
                raw, llm_ms = ollama_generate_prompt(build_chatter_prompt(theme, meal), num_predict=CHATTER_NUM_PREDICT)
                text = sanitize_chatter(raw)
                if text is None:
                    log(f"chatter: unusable reply: {raw!r}")
            except Exception as e:
                log(f"chatter: ollama failed: {describe_error(e)}")
        fallback = text is None
        if fallback:
            text = random.choice(CHATTER_FALLBACKS[screen])
        if pooled or fallback:
            remember_fixed_chatter(text)  # /api/say で来たら事前合成 wav (/announce) で鳴らす
        log(f"chatter: screen={screen} theme={theme} slot={scenario_slot} req_slot={req.get('slot')!r} "
            f"text={text!r} fallback={fallback} llm_ms={llm_ms} pool={int(pooled)} llm_off={int(LLM_OFF)}")
        self._send_json(200, {"ok": True, "text": text, "theme": theme, "fallback": fallback, "llm_ms": llm_ms})

    def _handle_say(self):
        """POST /api/say {"text"}: 固定文 (生成しない) を発声する。ページがひとりごとを喋らせるのに使う。
        /api/chatter が返したプール・固定文なら /announce (事前合成 wav) で、それ以外 (LLM の生成文など) は /speak で鳴らす。"""
        req = self._read_json()
        if req is None:
            self._send_json(400, {"ok": False, "error": "invalid JSON body"})
            return
        text = req.get("text")
        if isinstance(text, str):
            text = text.strip()
        if not isinstance(text, str) or not (1 <= len(text) <= SAY_MAX_CHARS):
            self._send_json(400, {"ok": False, "error": f"text must be a string of 1..{SAY_MAX_CHARS} chars"})
            return
        if is_fixed_chatter(text):
            try:
                res = bridge_post("/announce", {
                    "id": CHATTER_ANNOUNCE_ID, "text": text, "cached_only": False, "urgent": True,
                })
            except Exception as e:
                log(f"say: announce failed: {describe_error(e)}")
                self._send_json(502, {"ok": False, "error": f"voice_bridge: {describe_error(e)}"})
                return
            muted = isinstance(res, dict) and res.get("muted") is True
            if not muted:
                mark_announce_started(text, queued=True)
            log(f"say: text={text!r} audio=announce pool=1 muted={muted}")
            self._send_json(200, {"ok": True})
            return
        try:
            bridge_speak(text)
        except Exception as e:
            log(f"say: speak failed: {describe_error(e)}")
            self._send_json(502, {"ok": False, "error": f"voice_bridge: {describe_error(e)}"})
            return
        log(f"say: text={text!r} audio=speak")
        self._send_json(200, {"ok": True})

    def _handle_info(self):
        """GET /api/info: 管理画面用の状態 (受付・モデル・voice_bridge/Ollama への接続・メニューの日付範囲)。副作用なし。"""
        menu = load_menu()
        dates = sorted(d["date"] for d in (menu or {}).get("days", [])
                       if isinstance(d, dict) and isinstance(d.get("date"), str))
        self._send_json(200, {
            "ok": True, "service": "talk_server", "accept": _accept["enabled"], "model": OLLAMA_MODEL,
            "bridge_ok": probe_url(BRIDGE_BASE + "/status"),
            "ollama_ok": probe_url(ollama_root(OLLAMA_URL) + "/api/tags"),
            "menu": {"first": dates[0], "last": dates[-1], "count": len(dates)} if dates else None,
            "menu_sync": live.menu_sync_status(),
        })

    def _handle_accept(self):
        """POST /api/accept {"enabled": true|false}: 受付の有効/無効を切り替える (メモリ内のみ)。"""
        req = self._read_json()
        if req is None or not isinstance(req.get("enabled"), bool):
            self._send_json(400, {"ok": False, "error": "enabled must be true or false"})
            return
        _accept["enabled"] = req["enabled"]
        log(f"accept: enabled={_accept['enabled']}")
        self._send_json(200, {"ok": True, "accept": _accept["enabled"]})

    def _handle_stop(self):
        """POST /api/stop: 発話・アナウンスの再生をその場で止め、待ちも捨てる (bridge の /stop_playback)。"""
        clear_announce_estimate()
        try:
            res = bridge_post("/stop_playback", {})
        except Exception as e:
            log(f"stop: bridge failed: {describe_error(e)}")
            self._send_json(502, {"ok": False, "error": f"voice_bridge: {describe_error(e)}"})
            return
        log(f"stop: dropped={res.get('dropped') if isinstance(res, dict) else None}")
        self._send_json(200, {"ok": True})

    def _handle_playback(self):
        """GET /api/playback: 何か (発話・アナウンス) を再生中なら speaking=true。
        発話: bridge /status の speaking (合成〜再生の間) または queue_length>0。
        アナウンス: /announce_state の再生中らしいキー、または /api/play からの鳴り終わりの見積もり時間内。
        """
        speech = announce = False
        try:
            st = bridge_get("/status")
            speech = bool(st.get("speaking")) or (st.get("queue_length") or 0) > 0
        except Exception as e:
            log(f"playback: bridge status failed: {describe_error(e)}")
        try:
            announce = announce_state_busy(bridge_get("/announce_state"))
        except Exception as e:
            log(f"playback: announce_state failed: {describe_error(e)}")
        estimated = announce_estimated_busy()
        self._send_json(200, {
            "speaking": speech or announce or estimated,
            "speech": speech, "announce": announce, "estimated": estimated,
        })


def main():
    server = ThreadingHTTPServer((BIND, PORT), TalkHandler)
    server.daemon_threads = True
    log(f"talk_server listening on http://{BIND}:{PORT}/ (bridge={BRIDGE_BASE}, ollama={OLLAMA_URL}, model={OLLAMA_MODEL})")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        log("shutting down")
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
