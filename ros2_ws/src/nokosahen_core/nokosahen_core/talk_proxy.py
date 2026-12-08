"""iPad対話サービス(2台目Jetsonの ipad_talk/talk_server.py、既定ポート8200)を、管理画面から見て操作するための中継(純Python、ROS非依存)。

【2026-12-01追加】docs/jetson2_team_changes.md の「管理画面との連携」。bgm_proxy.py / announce_events_proxy.py と同じ流儀(標準ライブラリのurllibのみ)。
talk_server には認証が無い。ブラウザから直接呼ばせず、管理画面のログイン・権限(talk.control / talk.stop)の内側に閉じ込めるための薄いプロキシ。

- 宛先は設定(パラメータ talk_server_url。既定は空=未設定)。IPはコードに書かない。http/https以外は未設定扱い。
- 転送するのは許可リスト(4つだけ)。呼び出し側が自由なパスや本文を指定する経路は無い:
    状態   GET  /api/info    (古い talk_server で 404 のときだけ GET /api/status で、応答の有無だけ見る)
    停止   POST /api/stop    本文 {}
    受付   POST /api/accept  本文 {"enabled": bool}
    テスト POST /api/say     本文 {"text": 固定文}(固定文はこのファイルの TEST_TEXT。呼び出し側は文を指定できない)
- タイムアウトは短い(既定3秒)。失敗しても例外は外へ出さず、「応答なし」として返す(管理画面を固めない)。
- 応答は画面に出す前に、型と長さを検証して、決まった項目だけを取り出す(本文は64KBまで)。
"""

from __future__ import annotations

import json
import re
import time
import urllib.error
import urllib.request
from typing import Any, Dict, List, Optional, Tuple
from urllib.parse import urlsplit

TALK_TIMEOUT_S = 3.0
MAX_BODY = 64 * 1024
MAX_STR = 80
# テスト発話の固定文(短く、talk_server の /api/say の上限80文字以内)
TEST_TEXT = "テスト発話です。聞こえますか。"
NOT_CONFIGURED = "iPad対話サーバーが未設定です(talk_server_url が空です)"
_DATE_RE = re.compile(r"^\d{4}-\d{2}-\d{2}$")
# iPad用ページ: (ラベル, パス)。パスは talk_server が配信するもの
PAGES: Tuple[Tuple[str, str], ...] = (("開始画面(日付・シナリオ)", "/start"), ("気分ボタン", "/mood"), ("マイク(音声入力)", "/"))


def _clean_url(raw: Any) -> str:
    """http/https の URL だけ受け付ける(末尾の / は除く)。それ以外は空文字=未設定。"""
    if not isinstance(raw, str):
        return ""
    text = raw.strip().rstrip("/")
    try:
        parts = urlsplit(text)
    except ValueError:
        return ""
    if parts.scheme not in ("http", "https") or not parts.netloc or parts.query or parts.fragment:
        return ""
    return text


def _short(value: Any) -> Optional[str]:
    return value[:MAX_STR] if isinstance(value, str) and value else None


def validate_info(body: Any) -> Dict[str, Any]:
    """talk_server の /api/info の応答から、画面に出す項目だけを型と長さを確かめて取り出す。"""
    d = body if isinstance(body, dict) else {}
    menu = d.get("menu")
    menu_out = None
    if isinstance(menu, dict):
        first, last, count = menu.get("first"), menu.get("last"), menu.get("count")
        if (isinstance(first, str) and _DATE_RE.match(first) and isinstance(last, str) and _DATE_RE.match(last)
                and isinstance(count, int) and not isinstance(count, bool) and 0 <= count <= 10000):
            menu_out = {"first": first, "last": last, "count": count}
    out = {
        "accept": d["accept"] if isinstance(d.get("accept"), bool) else None,
        "model": _short(d.get("model")),
        "bridge_ok": d["bridge_ok"] if isinstance(d.get("bridge_ok"), bool) else None,
        "ollama_ok": d["ollama_ok"] if isinstance(d.get("ollama_ok"), bool) else None,
        "menu": menu_out,
    }
    if isinstance(d.get("menu_sync"), dict):     # 古い talk_server には無い。あるときだけ足す(足すだけで、ほかの項目は変えない)
        out["menu_sync"] = validate_menu_sync(d["menu_sync"])
    return out


def validate_menu_sync(ms: Dict[str, Any]) -> Dict[str, Any]:
    """talk_server の /api/info の menu_sync(本体のメニュー・残数との同期の状態)から、画面に出す項目だけを型と長さを確かめて取り出す。"""
    def tri(v: Any) -> Optional[bool]:
        return v if isinstance(v, bool) else None

    def num(v: Any, hi: float) -> Optional[float]:
        return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) and 0 <= v <= hi else None

    count = ms.get("count")
    err = ms.get("error")
    return {
        "enabled": tri(ms.get("enabled")), "ok": tri(ms.get("ok")), "usable": tri(ms.get("usable")),
        "count": count if isinstance(count, int) and not isinstance(count, bool) and 0 <= count <= 1000 else None,
        "age_s": num(ms.get("age_s"), 1e7), "stale": tri(ms.get("stale")),
        "last_attempt_at": _short(ms.get("last_attempt_at")) if len(str(ms.get("last_attempt_at"))) <= 40 else None,
        "last_success_at": _short(ms.get("last_success_at")) if len(str(ms.get("last_success_at"))) <= 40 else None,
        "error": err[:40] if isinstance(err, str) and re.fullmatch(r"[A-Za-z0-9_]*", err[:40] or "") else "",
    }


class TalkProxy:
    def __init__(self, base_url: str = "", public_url: str = "", timeout_s: float = TALK_TIMEOUT_S,
                 clock=time.time) -> None:
        self.base_url = _clean_url(base_url)
        # iPadが開くURL(Tailscale等のhttps)。空なら base_url と同じ
        self.public_url = _clean_url(public_url) or self.base_url
        self.timeout_s = float(timeout_s)
        self._clock = clock

    @property
    def configured(self) -> bool:
        return bool(self.base_url)

    def links(self) -> List[Dict[str, str]]:
        if not self.public_url:
            return []
        return [{"label": label, "url": self.public_url + path} for label, path in PAGES]

    # ---- 通信(許可リストの4つ以外は、ここから先に出さない) ----
    def _request(self, method: str, path: str, payload: Optional[Dict[str, Any]] = None) -> Tuple[int, Any]:
        """(HTTPステータス, 解析したJSON)。接続失敗・タイムアウト・壊れた応答は例外。HTTPエラーもステータスで返す。"""
        req = urllib.request.Request(
            self.base_url + path,
            data=None if payload is None else json.dumps(payload, ensure_ascii=False).encode("utf-8"),
            headers={"Content-Type": "application/json"} if payload is not None else {},
            method=method,
        )
        try:
            res = urllib.request.urlopen(req, timeout=self.timeout_s)
            code = res.status
        except urllib.error.HTTPError as exc:
            res, code = exc, exc.code
        try:
            raw = res.read(MAX_BODY + 1)
        finally:
            res.close()
        if len(raw) > MAX_BODY:
            raise ValueError("応答が大きすぎます")
        return code, json.loads(raw.decode("utf-8")) if raw else {}

    def _stamp(self, out: Dict[str, Any]) -> Dict[str, Any]:
        out["checked_at"] = round(self._clock(), 1)
        out["links"] = self.links()
        return out

    def get_state(self) -> Dict[str, Any]:
        """画面用の状態。reachable=False は「応答なし」。state の各項目が None のものは「不明」。"""
        if not self.configured:
            return {"ok": True, "configured": False, "reachable": False, "error": NOT_CONFIGURED, "state": None, "links": []}
        try:
            code, body = self._request("GET", "/api/info")
            if code == 404:
                # 古い talk_server(受付の切り替え・状態詳細が無い版)。応答の有無だけ確かめる
                code2, _ = self._request("GET", "/api/status")
                return self._stamp({"ok": True, "configured": True, "reachable": True, "legacy": True,
                                    "state": {"accept": None, "model": None, "bridge_ok": code2 == 200,
                                              "ollama_ok": None, "menu": None}})
            if code != 200 or not isinstance(body, dict):
                return self._stamp({"ok": True, "configured": True, "reachable": False, "error": f"想定外の応答です(HTTP {code})", "state": None})
            return self._stamp({"ok": True, "configured": True, "reachable": True, "state": validate_info(body)})
        except Exception as exc:  # noqa: BLE001 - 接続失敗・タイムアウト・壊れたJSONは全て「応答なし」
            return self._stamp({"ok": True, "configured": True, "reachable": False,
                                "error": f"応答がありません: {type(exc).__name__}", "state": None})

    def _post(self, path: str, payload: Dict[str, Any], okmsg: str) -> Dict[str, Any]:
        if not self.configured:
            return {"ok": False, "configured": False, "error": NOT_CONFIGURED, "message": NOT_CONFIGURED}
        try:
            code, body = self._request("POST", path, payload)
        except Exception as exc:  # noqa: BLE001
            msg = f"iPad対話サーバーから応答がありません({type(exc).__name__})"
            return {"ok": False, "configured": True, "reachable": False, "error": msg, "message": msg}
        ok = code == 200 and isinstance(body, dict) and body.get("ok") is True
        if ok:
            out: Dict[str, Any] = {"ok": True, "configured": True, "reachable": True, "message": okmsg}
            if isinstance(body, dict) and isinstance(body.get("accept"), bool):
                out["accept"] = body["accept"]
            return out
        detail = _short(body.get("message")) if isinstance(body, dict) else None
        if code == 503:
            msg = "受付を停止中のため、受け付けられませんでした"
        elif code == 404:
            msg = "この版のiPad対話サーバーはこの操作に未対応です(更新が必要です)"
        else:
            msg = detail or f"iPad対話サーバーが拒否しました(HTTP {code})"
        return {"ok": False, "configured": True, "reachable": True, "error": msg, "message": msg, "status": code}

    def stop(self) -> Dict[str, Any]:
        return self._post("/api/stop", {}, "しゃべっている内容を止めました")

    def say_test(self) -> Dict[str, Any]:
        return self._post("/api/say", {"text": TEST_TEXT}, "テスト発話を送りました")

    def set_accept(self, enabled: Any) -> Tuple[int, Dict[str, Any]]:
        """(HTTPステータス, 応答)。enabled が真偽値でなければ400で、talk_server へは送らない。"""
        if not isinstance(enabled, bool):
            msg = "enabled は true / false で指定してください"
            return 400, {"ok": False, "error": "bad_request", "message": msg}
        return 200, self._post("/api/accept", {"enabled": enabled}, "受付を再開しました" if enabled else "受付を停止しました")


def talk_display_url(proxy: Any) -> str:
    """頭部ディスプレイ(iPad表示の「iPad対話」モード)が iframe で開くURL = 公開URL(なければ宛先)+ /start。未設定・認証情報つきは空。"""
    pub = getattr(proxy, "public_url", "")
    if not pub or "@" in urlsplit(pub).netloc:
        return ""
    return pub + "/start"


# 管理画面の POST /api/talk/command の cmd(許可リスト)
COMMANDS = ("stop", "say_test", "accept")
