# -*- coding: utf-8 -*-
"""menu_sync.py — talk_server が、本体(1台目)のメニュー名・残数を読んで、会話(おすすめ・説明)に使うための部品 (2026-12-06)。

標準ライブラリのみ。talk_server.py から `import menu_sync as live` で使う (班員の原本に足す差分を薄くするため、別ファイルにした)。
TALK_MENU_SOURCE_URL が空 (既定) なら、どの関数も通信せず、空の結果を返す = 従来どおり menu.json だけ。
仕様と使い方: docs/ipad_talk_menu_sync.md

環境変数:
  TALK_MENU_SOURCE_URL  本体の GET /api/menu_snapshot の URL (例 http://198.51.100.2:8090/api/menu_snapshot)。既定は空
  TALK_MENU_SOURCE_TTL  スナップショットを使い回す秒数 (既定 15)
"""
import json
import os
import re
import threading
import time
import unicodedata
import urllib.error
import urllib.request
from datetime import datetime


def log(msg):
    print(f"[{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}] {msg}", flush=True)


def describe_error(e):
    if isinstance(e, urllib.error.HTTPError):
        return f"HTTP {e.code} {e.reason}"
    if isinstance(e, urllib.error.URLError):
        return f"connection failed: {e.reason}"
    return f"{type(e).__name__}: {e}"


# ---- 設定 ----
# 空 (既定) なら何もしない = 従来どおり menu.json だけ。設定したときだけ、本体の GET /api/menu_snapshot を読んで
# 会話 (おすすめ・説明) に使う。取得に失敗した・古いときは menu.json に戻し、残数の話はしない (嘘の残数を言わない)。
MENU_SOURCE_URL = os.environ.get("TALK_MENU_SOURCE_URL", "").strip()
MENU_SOURCE_TIMEOUT = 3        # 本体への取得タイムアウト (秒)
MENU_SOURCE_STALE_SEC = 120    # この秒数より古いデータ (本体が出した時刻から数える) は使わない
MENU_SOURCE_MAX_BYTES = 32 * 1024
MENU_LOW_COUNT = 3             # 残りわずか: 残数がこの食数以下
MENU_LOW_RATIO = 0.2           # 残りわずか: 残数が初期食数のこの割合以下


def _menu_ttl_from_env():
    try:
        v = float(os.environ.get("TALK_MENU_SOURCE_TTL", "15"))
    except ValueError:
        return 15.0
    return v if v >= 0 else 15.0


MENU_SOURCE_TTL = _menu_ttl_from_env()


# ---- 本体(1台目)のメニュー名・残数 (取得・判定・プロンプト。2026-12-06) ----
_live = {"items": [], "attempt": 0.0, "fetched": 0.0, "data_age": None, "ok": None, "error": "",
         "attempt_wall": None, "success_wall": None}
_live_lock = threading.Lock()
LIVE_STATE_TEXT = {"soldout": "売り切れ", "unknown": "残数は不明"}
# 自由会話・気分の両方に渡す約束 (嘘の残数を言わせないための指示)
LIVE_RULES = (
    "- 売り切れのメニューはおすすめしない。名前も出さない。\n"
    "- 残りわずかのメニューをすすめるときは、「残りわずかです」と伝えてよい。\n"
    "- 残数が多いメニューを優先してすすめる。\n"
    "- 残数は不明のメニューは、残数について何も言わない。\n"
    "- ここに書いていない残数・食数・メニューは、言わない。\n"
)


def _nonneg_int(v):
    return v if isinstance(v, int) and not isinstance(v, bool) and v >= 0 else None


def parse_snapshot(obj):
    """本体の /api/menu_snapshot の応答を (項目のリスト, データの古さ[秒]または None) にする。形が違えば ValueError。
    項目は {"name", "initial", "remaining", "sold_out"} だけを、型を確かめて取り出す (余計な項目は捨てる)。"""
    if not isinstance(obj, dict) or not isinstance(obj.get("items"), list) or obj.get("ok") is False:
        raise ValueError("bad_response")
    items = []
    for it in obj["items"][:24]:
        if not isinstance(it, dict) or not isinstance(it.get("name"), str):
            continue
        name = it["name"].strip()[:40]
        if not name:
            continue
        items.append({"name": name, "initial": _nonneg_int(it.get("initial")),
                      "remaining": _nonneg_int(it.get("remaining")), "sold_out": it.get("sold_out") is True})
    age = obj.get("age_s")
    age = float(age) if isinstance(age, (int, float)) and not isinstance(age, bool) and age >= 0 else None
    return items, age


def stock_state(remaining, initial, sold_out=False):
    """残数の状態: soldout / low (残りわずか) / ok / unknown。残数が不明 (None) で売り切れとも言えないときは unknown。"""
    if sold_out is True or remaining == 0:
        return "soldout"
    if remaining is None:
        return "unknown"
    if remaining <= MENU_LOW_COUNT or (initial and initial > 0 and remaining / initial <= MENU_LOW_RATIO):
        return "low"
    return "ok"


def annotate_stock(item):
    """項目に state と label (画面に出す短い文: 「残り12食」「売り切れ」。不明は空) を足した新しい dict。"""
    state = stock_state(item["remaining"], item["initial"], item["sold_out"])
    if state == "soldout":
        label = "売り切れ"
    elif state in ("ok", "low"):
        label = f"残り{item['remaining']}食"
    else:
        label = ""
    return dict(item, state=state, label=label)


def _short_error(e):
    if isinstance(e, urllib.error.HTTPError):
        return f"http_{e.code}"
    if isinstance(e, ValueError):
        return str(e) if str(e) in ("bad_response", "too_large") else "bad_response"
    if isinstance(e, TimeoutError) or "timed out" in str(e):
        return "timeout"
    return "connection_failed"


def refresh_live_menu(force=False):
    """本体のスナップショットを取り直す (TTL のあいだは取り直さない。失敗でもTTLのあいだは再試行しない)。URL が空なら何もしない。"""
    if not MENU_SOURCE_URL:
        return
    with _live_lock:
        now = time.monotonic()
        if not force and _live["attempt"] and now - _live["attempt"] < MENU_SOURCE_TTL:
            return
        _live["attempt"] = now
        _live["attempt_wall"] = time.time()
        try:
            with urllib.request.urlopen(MENU_SOURCE_URL, timeout=MENU_SOURCE_TIMEOUT) as resp:
                body = resp.read(MENU_SOURCE_MAX_BYTES + 1)
            if len(body) > MENU_SOURCE_MAX_BYTES:
                raise ValueError("too_large")
            items, age = parse_snapshot(json.loads(body.decode("utf-8")))
        except Exception as e:
            _live.update(items=[], ok=False, error=_short_error(e), data_age=None)
            log(f"menu_sync: fetch failed: {_live['error']} ({describe_error(e)})")
            return
        _live.update(items=items, ok=True, error="", data_age=age, fetched=now, success_wall=time.time())


def _live_age_locked():
    if _live["data_age"] is None:
        return None
    return _live["data_age"] + max(0.0, time.monotonic() - _live["fetched"])


def live_menu_items(refresh=True):
    """会話に使ってよい、本体のいまのメニュー (state・label つき)。使えない (未設定・取得失敗・古い・空) ときは []。
    データの古さが分からないもの (本体が時刻を出せない) も使わない (嘘の残数を言わないため)。"""
    if not MENU_SOURCE_URL:
        return []
    if refresh:
        refresh_live_menu()
    with _live_lock:
        age = _live_age_locked()
        if _live["ok"] is not True or not _live["items"] or age is None or age > MENU_SOURCE_STALE_SEC:
            return []
        return [annotate_stock(it) for it in _live["items"]]


def menu_sync_status(refresh=True):
    """管理画面用の同期の状態 (/api/info・/api/status の menu_sync)。"""
    if not MENU_SOURCE_URL:
        return {"enabled": False, "ok": None, "usable": False, "count": 0, "age_s": None, "stale": None,
                "last_attempt_at": None, "last_success_at": None, "error": ""}
    if refresh:
        refresh_live_menu()
    usable = bool(live_menu_items(refresh=False))
    with _live_lock:
        age = _live_age_locked()
        iso = lambda t: datetime.fromtimestamp(t).astimezone().isoformat(timespec="seconds") if t else None
        return {"enabled": True, "ok": _live["ok"], "usable": usable, "count": len(_live["items"]),
                "age_s": None if age is None else round(age, 1),
                "stale": None if _live["ok"] is None else (age is None or age > MENU_SOURCE_STALE_SEC),
                "last_attempt_at": iso(_live["attempt_wall"]), "last_success_at": iso(_live["success_wall"]),
                "error": _live["error"]}


def _stock_order(item):
    group = {"soldout": 2, "unknown": 1}.get(item["state"], 0)
    return (group, -(item["remaining"] or 0))


def stock_line(item):
    """プロンプトに入れる1品の文: 「Aランチ: 残り12食」「麺: 売り切れ」「カレー: 残り2食 (残りわずか)」。"""
    if item["state"] in LIVE_STATE_TEXT:
        text = LIVE_STATE_TEXT[item["state"]]
    else:
        text = item["label"] + (" (残りわずか)" if item["state"] == "low" else "")
    return item["name"] + ": " + text


def live_prompt_block():
    """自由会話のプロンプトに足す「いまのメニューと残数」(残数の多い順) と約束。使えないときは ""。"""
    items = live_menu_items()
    if not items:
        return ""
    return (
        "\nいまのメニューと残数 (食堂のロボット本体の情報。残数の多い順):\n"
        + "".join("- " + stock_line(it) + "\n" for it in sorted(items, key=_stock_order))
        + "メニューやおすすめをきかれたら、この一覧をもとに答える。\n" + LIVE_RULES
    )


def _norm_name(s):
    return unicodedata.normalize("NFKC", s).replace(" ", "").replace("　", "").lower()


SLOT_NAME_RE = re.compile(r"^([abc])(ランチ|定食|セット|メニュー|ごはん|ご飯)?$")


def match_live_stock(names):
    """{slot: メニュー名} (A/B/C の3品) に、本体の同じメニューの state・label を対応づける。{slot: 項目}。
    対応は、名前が同じ → 一方がもう一方を含む → 本体の名前が「A」「Aランチ」などスロット名、の順。
    対応するものが無ければ、そのスロットは入らない (= 残数の話をしない)。本体が使えないときは {}。"""
    items = live_menu_items()
    if not items:
        return {}
    out, used = {}, set()
    normed = [(i, _norm_name(it["name"])) for i, it in enumerate(items)]
    for rule in ("eq", "in", "slot"):
        for slot, name in names.items():
            if slot in out:
                continue
            n = _norm_name(name)
            for i, m in normed:
                if i in used:
                    continue
                if rule == "eq":
                    hit = m == n
                elif rule == "in":
                    hit = len(m) >= 2 and len(n) >= 2 and (m in n or n in m)
                else:
                    mm = SLOT_NAME_RE.match(m)
                    hit = bool(mm) and mm.group(1).upper() == slot
                if hit:
                    out[slot] = items[i]
                    used.add(i)
                    break
    return out


def stock_public(stock):
    return {s: {"name": it["name"], "remaining": it["remaining"], "state": it["state"], "label": it["label"]}
            for s, it in stock.items()}


def pick_slot(stock, preferred):
    """preferred が売り切れなら、売り切れでないスロットのうち残数が最も多いものにする (全部売り切れ・対応なしならそのまま)。"""
    if not stock or stock.get(preferred, {}).get("state") != "soldout":
        return preferred
    ok = [(s, it) for s, it in stock.items() if it["state"] != "soldout"]
    if not ok:
        return preferred
    return min(ok, key=lambda p: _stock_order(p[1]))[0]


def stock_suffix(item):
    if item is None:
        return ""
    if item["state"] == "soldout":
        return " [売り切れ]"
    if item["state"] == "unknown":
        return ""
    return " [" + item["label"] + ("・残りわずか" if item["state"] == "low" else "") + "]"


def soldout_names(stock):
    return [it["name"] for it in (stock or {}).values() if it["state"] == "soldout"]


def stock_rules_text(stock):
    """気分のプロンプトに足す、残数の約束 (対応するメニューが無いときは "")。"""
    if not stock:
        return ""
    return "\n本体のいまの残数がメニュー名のうしろの [ ] に書いてあります。\n" + LIVE_RULES
