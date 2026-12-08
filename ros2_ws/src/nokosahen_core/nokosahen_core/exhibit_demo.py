"""展示デモ(OCR画像の表示だけのページ)。管理画面のサーバ(8090)に同居する、読み取り専用の公開ページ(2026-12-01追加)。

既定は**停止**。管理画面のカード「展示デモ(OCR画像)」で「起動」したあいだだけ、ログインなしで見られる。
停止中は、下の4つのパスすべてが 404(簡素な応答)で、画像も返さない。起動状態は**メモリ上だけ**(再起動で停止に戻る。ファイルに保存しない)。
自動停止タイマー(分)は任意(既定なし=0)。起動時にN分後を期限にし、期限を過ぎたら次のアクセスで停止として扱う(別スレッドは使わない)。

公開するパス(**完全一致、または、固定の形(整数だけ)**。ここに無いパスは /demo 配下でも 404。ファイル名をURLで受け取らないので、`../`・絶対パス・%エンコードは意味を持たない)
  GET /demo, /demo/       表示ページ(HTML。外部のCDN・フォントは使わない)
  GET /demo/api/state     {enabled, images:{main,side}, readings, stages, result, snap} (画像の版 rev と更新時刻、OCRの確定値のテキスト。
                          snap=加工の途中経過の「1コマ」の識別子。あるときは、左の画像も、そのコマの1段目(stage/0)になる)
  GET /demo/img/main      OCRの確認画像(既定は OCR の /api/preview.jpg=ROI枠・読み取り値つき。image_dir を指定したときは、そのフォルダの最新の1枚)
  GET /demo/img/side      認識に渡している前処理後の画像(OCRの /api/processed.jpg。image_dirのときは無し)
  GET /demo/img/stage/<n> 加工の途中経過の n 番目の画像(n は 0〜段階数-1 の整数だけ。/demo/api/state の stages の index。2026-12-01追加)
同じコマにそろえる(2026-12-01): 段階がある(OCR接続)ときは、左の大きい画像(カメラの映像+枠)も、右の各段階も、同じ1つのスナップショット
  (snap)から出す。画像のURLは /demo/img/stage/<n>?s=<snap>(その snap のコマだけ返す。入れ替わって無ければ404。直近 KEEP_SNAPS コマ保持)。
  ページ側は、1コマぶんの画像を全部読み込み終わってから、まとめて差し替える(途中の、そろっていない状態は出さない。失敗したら前のコマのまま)。
  段階が無いとき(OCR未接続・旧版・image_dir)は、従来どおり /demo/img/main(・side)。
加工の途中経過: 1つのスロットが「元の映像→切り出し→白黒→拡大・補正→二値化→1文字ずつ」と加工されて数字になるまでを、ページが順番に自動で見せる。
  画像はOCR側の /api/stages.json(OcrAdminProxy.get_stages)。展示デモが起動中だけ取りに行き、1.5秒キャッシュ。段階の名前・説明は下の STAGE_INFO(来場者向けの言い方)。
画像の置き場所: 既定は、既存の管理画面の中継(OcrAdminProxy。ocr_admin_url、既定 http://127.0.0.1:8091)。ファイルから出したいときだけ
  ノードのパラメータ exhibit_demo_image_dir(または環境変数 NOKOSAHEN_EXHIBIT_DEMO_IMAGE_DIR)にフォルダを指定する(直下の jpg/png だけ。
  シンボリックリンク・サブフォルダは見ない。最新1枚だけ返す)。
管理画面側(ログイン必須)は dashboard_common の /api/exhibit_demo(GET=状態、POST=起動/停止/自動停止の分数)。権限は roles.py
  (demo.control=付与可能、demo.stop=止める方向なので誰でも)。
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import threading
import time
from urllib.parse import parse_qs, urlparse
from typing import Any, Callable, Dict, List, Optional, Tuple

from .display_routes import RateLimiter

DEMO_PREFIX = "/demo"
PATH_PAGE = ("/demo", "/demo/")
PATH_STATE = "/demo/api/state"
PATH_IMAGES = {"/demo/img/main": "main", "/demo/img/side": "side"}
PATH_STAGE_PREFIX = "/demo/img/stage/"
_STAGE_INDEX_RE = re.compile(r"[0-9]{1,2}")
_SNAP_RE = re.compile(r"[0-9a-f]{12}")
KEEP_SNAPS = 4   # 画像を取りに来る途中でキャッシュが入れ替わっても、同じコマの画像を返せるように、直近のコマを残す数
# OCRの実際の前処理(tablet_ocr_reader.build_stage_images)の段階名 -> (来場者向けの名前, 説明)。最後の「読み取り」は画像ではなく数字(state の result)
STAGE_INFO = {
    "frame": ("カメラの映像", "タブレットを映した映像の中から、数字がある場所(緑の枠)を見つけます。"),
    "crop": ("数字の部分を切り出す", "枠の中だけを取り出します。"),
    "gray": ("白黒にする", "色の情報をなくして、明るさだけにします。"),
    "enlarge": ("大きくして整える", "小さな数字を拡大して、見やすく整えます。"),
    "binary": ("白と黒だけにする", "明るさの境目で、文字と背景をはっきり分けます。"),
    "digits": ("1文字ずつ見つける", "数字を1つずつに分けて、枠をつけます。"),
}
MAX_STAGES = len(STAGE_INFO)
ENV_IMAGE_DIR = "NOKOSAHEN_EXHIBIT_DEMO_IMAGE_DIR"
MAX_AUTO_OFF_MIN = 24 * 60
CACHE_TTL_S = 1.5
MAX_IMAGE_BYTES = 4_000_000
IMAGE_EXTS = (".jpg", ".jpeg", ".png")
PER_CLIENT_PER_MIN = 240
OFF_TEXT = "展示デモは現在停止中です。"

_CSP = ("default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src 'self'; connect-src 'self'; "
        "base-uri 'none'; form-action 'none'; frame-ancestors 'none'")


def is_demo_path(path: str) -> bool:
    return path == DEMO_PREFIX or path.startswith(DEMO_PREFIX + "/")


def resolve_image_dir(value: Any = "") -> str:
    """パラメータが空なら環境変数。空のままなら""(OCRの中継を使う)。"""
    v = str(value or "").strip() or os.environ.get(ENV_IMAGE_DIR, "").strip()
    return os.path.expanduser(v) if v else ""


def validate_update(data: Any) -> Tuple[Optional[Dict[str, Any]], str]:
    """POST /api/exhibit_demo のボディを検証する。(正規化した辞書, エラー)。許すキーは enabled(bool)・auto_off_min(0〜1440の整数)だけ。"""
    if not isinstance(data, dict) or not data or not set(data) <= {"enabled", "auto_off_min"}:
        return None, 'リクエストは {"enabled": true/false, "auto_off_min": 分} だけにしてください(どちらか一方でも可)'
    out: Dict[str, Any] = {}
    if "enabled" in data:
        if not isinstance(data["enabled"], bool):
            return None, "enabled は true / false で指定してください"
        out["enabled"] = data["enabled"]
    if "auto_off_min" in data:
        m = data["auto_off_min"]
        if isinstance(m, bool) or not isinstance(m, int) or not 0 <= m <= MAX_AUTO_OFF_MIN:
            return None, f"auto_off_min は 0〜{MAX_AUTO_OFF_MIN} の整数(0=自動では止めない)で指定してください"
        out["auto_off_min"] = m
    return out, ""


class ExhibitDemo:
    def __init__(self, ocr: Any = None, image_dir: str = "", clock: Callable[[], float] = time.monotonic,
                 wall: Callable[[], float] = time.time, cache_ttl_s: float = CACHE_TTL_S,
                 limiter: Optional[RateLimiter] = None, per_client_per_min: int = PER_CLIENT_PER_MIN,
                 stage_source: Any = None) -> None:
        self._ocr = ocr
        self._stage_source = stage_source   # get_stages() を持つもの。省略時は ocr(PCのローカル確認では見本を渡す)
        self._dir = (image_dir or "").strip()
        self._clock = clock
        self._wall = wall
        self._ttl = float(cache_ttl_s)
        self._limiter = limiter or RateLimiter(clock=clock)
        self._limit = int(per_client_per_min)
        self._lock = threading.Lock()
        self._enabled = False
        self._deadline: Optional[float] = None
        self._auto_off_min = 0
        self._last_on_wall: Optional[float] = None
        # kind -> {"t": 取得した時刻, "code", "data", "ctype", "rev", "changed": 画像が変わった壁時計の時刻, "count"}
        self._cache: Dict[str, Dict[str, Any]] = {}
        self._readings_cache: Optional[Tuple[float, List[Dict[str, Any]]]] = None
        self._stages_cache: Optional[Tuple[float, Optional[Dict[str, Any]]]] = None
        self._snaps: Dict[str, Dict[str, Any]] = {}   # コマの識別子(snap) -> _stages() の結果。古い順。?s=<snap> で、そのコマの画像を返す

    # ------------------------------------------------------------ 起動/停止
    def _expire_locked(self) -> None:
        if self._enabled and self._deadline is not None and self._clock() >= self._deadline:
            self._enabled = False
            self._deadline = None
            self._cache.clear()
            self._readings_cache = None
            self._stages_cache = None
            self._snaps.clear()

    @property
    def enabled(self) -> bool:
        with self._lock:
            self._expire_locked()
            return self._enabled

    def update(self, data: Any) -> Tuple[int, Dict[str, Any]]:
        """(HTTPステータス, 応答)。権限は呼び出し元(dashboard_common)で確認済み。"""
        req, err = validate_update(data)
        if req is None:
            return 400, {"ok": False, "error": "bad_request", "message": err}
        with self._lock:
            self._expire_locked()
            if "auto_off_min" in req:
                self._auto_off_min = req["auto_off_min"]
            if "enabled" in req:
                if req["enabled"] and not self._enabled:
                    self._enabled = True
                    self._last_on_wall = self._wall()
                elif not req["enabled"]:
                    self._enabled = False
                    self._cache.clear()
                    self._readings_cache = None
                    self._stages_cache = None
                    self._snaps.clear()
            # 起動中に分数を変えた・起動した: 今から数え直す。0なら期限なし。停止中は期限なし
            if self._enabled and ("enabled" in req or "auto_off_min" in req):
                self._deadline = self._clock() + self._auto_off_min * 60.0 if self._auto_off_min > 0 else None
            elif not self._enabled:
                self._deadline = None
        return 200, self.status(with_images=False)

    def status(self, with_images: bool = True) -> Dict[str, Any]:
        with self._lock:
            self._expire_locked()
            enabled = self._enabled
            remaining = None
            if enabled and self._deadline is not None:
                remaining = max(0, int(self._deadline - self._clock()))
            out: Dict[str, Any] = {
                "ok": True, "enabled": enabled, "path": DEMO_PREFIX, "auto_off_min": self._auto_off_min,
                "remaining_s": remaining, "last_on_at": self._last_on_wall,
                "source": "dir" if self._dir else ("ocr" if self._ocr is not None and getattr(self._ocr, "configured", False) else "none"),
                "image_count": None, "latest_at": None,
            }
        if with_images and enabled:   # 停止中はOCRにも触れない
            kinds = ["main"] if self._dir else ["main", "side"]
            ents = [self._load(k) for k in kinds]
            out["image_count"] = sum(1 for e in ents if e["code"] == 200) if not self._dir else self._dir_count()
            ts = [e["changed"] for e in ents if e["code"] == 200 and e.get("changed")]
            out["latest_at"] = max(ts) if ts else None
        return out

    # ------------------------------------------------------------ 画像の取得
    def _dir_files(self) -> List[Tuple[float, str, int]]:
        found: List[Tuple[float, str, int]] = []
        try:
            with os.scandir(self._dir) as it:
                for e in it:
                    try:
                        if not e.name.lower().endswith(IMAGE_EXTS) or not e.is_file(follow_symlinks=False):
                            continue
                        st = e.stat(follow_symlinks=False)
                    except OSError:
                        continue
                    if 0 < st.st_size <= MAX_IMAGE_BYTES:
                        found.append((st.st_mtime, e.path, st.st_size))
        except OSError:
            return []
        return found

    def _dir_count(self) -> int:
        return len(self._dir_files())

    @staticmethod
    def _sniff(data: bytes) -> Optional[str]:
        if data[:3] == b"\xff\xd8\xff":
            return "image/jpeg"
        if data[:8] == b"\x89PNG\r\n\x1a\n":
            return "image/png"
        return None

    def _fetch(self, kind: str) -> Tuple[int, bytes, str, Optional[float]]:
        if self._dir:
            if kind != "main":
                return 404, b"", "", None
            files = sorted(self._dir_files(), reverse=True)
            for mtime, path, _size in files[:3]:   # 読み込み中に消えた・壊れたときは、次に新しいもの
                try:
                    with open(path, "rb") as f:
                        data = f.read(MAX_IMAGE_BYTES + 1)
                except OSError:
                    continue
                ctype = self._sniff(data)
                if ctype and len(data) <= MAX_IMAGE_BYTES:
                    return 200, data, ctype, mtime
            return 404, b"", "", None
        if self._ocr is None or not getattr(self._ocr, "configured", False):
            return 404, b"", "", None
        code, data = self._ocr.get_image("preview" if kind == "main" else "processed")
        if code == 200 and data and self._sniff(data) == "image/jpeg":
            return 200, data, "image/jpeg", None
        return (404 if code == 404 else 502), b"", "", None

    def _load(self, kind: str) -> Dict[str, Any]:
        now = self._clock()
        with self._lock:
            ent = self._cache.get(kind)
            if ent is not None and now - ent["t"] < self._ttl:
                return ent
            prev = ent
        code, data, ctype, mtime = self._fetch(kind)
        rev = hashlib.sha1(data).hexdigest()[:12] if code == 200 else ""
        changed = None
        if code == 200:
            changed = mtime if mtime else (prev["changed"] if prev and prev["rev"] == rev else self._wall())
        ent = {"t": now, "code": code, "data": data, "ctype": ctype, "rev": rev, "changed": changed}
        with self._lock:
            if self._enabled:    # 取得中に停止された場合は溜めない
                self._cache[kind] = ent
        return ent

    def _readings(self) -> List[Dict[str, Any]]:
        if self._dir or self._ocr is None or not getattr(self._ocr, "configured", False):
            return []
        now = self._clock()
        with self._lock:
            if self._readings_cache is not None and now - self._readings_cache[0] < self._ttl:
                return self._readings_cache[1]
        out: List[Dict[str, Any]] = []
        try:
            st = self._ocr.get_state()
            for r in ((st.get("state") or {}).get("readings") or []):
                v = r.get("confirmed")
                if r.get("seen") and isinstance(v, (int, float, str)) and not isinstance(v, bool):
                    out.append({"label": str(r.get("label", ""))[:20], "value": str(v)[:12]})
        except Exception:  # noqa: BLE001  (OCRが落ちていても、画像側の表示は続ける)
            out = []
        with self._lock:
            self._readings_cache = (now, out)
        return out

    def _stages(self) -> Optional[Dict[str, Any]]:
        """加工の途中経過(1.5秒キャッシュ。失敗もキャッシュして、OCRを叩きすぎない)。
        {"label","value","stages":[{"index","key","name","desc","w","h","rev","data","ctype"}]} か None。"""
        src = self._stage_source if self._stage_source is not None else self._ocr
        if self._dir and self._stage_source is None:
            return None
        if src is None or not hasattr(src, "get_stages") or not getattr(src, "configured", True):
            return None
        now = self._clock()
        with self._lock:
            if self._stages_cache is not None and now - self._stages_cache[0] < self._ttl:
                return self._stages_cache[1]
        out: Optional[Dict[str, Any]] = None
        try:
            code, res = src.get_stages()
            if code == 200 and isinstance(res, dict):
                items = []
                for st in res.get("stages") or []:
                    info = STAGE_INFO.get(st.get("key"))
                    data = st.get("data")
                    ctype = self._sniff(data) if isinstance(data, bytes) else None
                    if info is None or ctype is None or len(data) > MAX_IMAGE_BYTES or len(items) >= MAX_STAGES:
                        continue
                    items.append({"index": len(items), "key": st["key"], "name": info[0], "desc": info[1],
                                  "w": int(st.get("w") or 0), "h": int(st.get("h") or 0),
                                  "rev": hashlib.sha1(data).hexdigest()[:12], "data": data, "ctype": ctype})
                if items:
                    v = res.get("value")
                    snap = hashlib.sha1("|".join(i["rev"] for i in items).encode("ascii")).hexdigest()[:12]
                    with self._lock:
                        old = self._snaps.get(snap)
                    out = {"label": str(res.get("label", ""))[:20],
                           "value": str(v)[:12] if isinstance(v, (int, float, str)) and not isinstance(v, bool) else None,
                           "stages": items, "snap": snap, "at": old["at"] if old else self._wall()}
        except Exception:  # noqa: BLE001  (OCRが落ちていても、ほかの表示は続ける)
            out = None
        with self._lock:
            if self._enabled:
                self._stages_cache = (now, out)
                if out is not None:
                    self._snaps.pop(out["snap"], None)
                    self._snaps[out["snap"]] = out
                    while len(self._snaps) > KEEP_SNAPS:
                        self._snaps.pop(next(iter(self._snaps)))
        return out

    def _snap_get(self, snap: str) -> Optional[Dict[str, Any]]:
        with self._lock:
            return self._snaps.get(snap) if _SNAP_RE.fullmatch(snap) else None

    # ------------------------------------------------------------ 公開ルート
    def handle_get(self, handler: Any, path: str) -> bool:
        """/demo 配下のGET。担当外のパスならFalse(呼び出し側が通常の処理へ)。担当なら応答まで済ませてTrue。"""
        if not is_demo_path(path):
            return False
        if not self.enabled:
            _send(handler, 404, OFF_TEXT.encode("utf-8"), "text/plain; charset=utf-8")
            return True
        client = str(handler.client_address[0]) if getattr(handler, "client_address", None) else "?"
        if not self._limiter.allow("demo", client, self._limit):
            _send(handler, 429, b"too many requests", "text/plain; charset=utf-8")
            return True
        if path in PATH_PAGE:
            _send(handler, 200, DEMO_HTML.encode("utf-8"), "text/html; charset=utf-8")
        elif path == PATH_STATE:
            body = {"enabled": True, "readings": self._readings(), "images": {}, "stages": [], "result": None, "snap": ""}
            stg = self._stages()
            if stg:
                body["stages"] = [{k: st[k] for k in ("index", "key", "name", "desc", "w", "h", "rev")} for st in stg["stages"]]
                body["result"] = {"label": stg["label"], "value": stg["value"]}
                body["snap"] = stg["snap"]
                # 左の大きい画像は、同じコマの1段目(カメラの映像+枠)。別に取りに行かない(同じコマ・OCRへの負荷も増やさない)
                body["images"]["main"] = {"rev": stg["stages"][0]["rev"], "at": stg["at"]}
            else:
                for kind in (["main"] if self._dir else ["main", "side"]):
                    e = self._load(kind)
                    body["images"][kind] = {"rev": e["rev"], "at": e["changed"]} if e["code"] == 200 else None
            _send(handler, 200, json.dumps(body, ensure_ascii=False).encode("utf-8"), "application/json; charset=utf-8")
        elif path.startswith(PATH_STAGE_PREFIX):
            tail = path[len(PATH_STAGE_PREFIX):]
            stg = None
            if _STAGE_INDEX_RE.fullmatch(tail):   # 整数(ASCIIの数字1〜2桁)だけ。範囲外・ほかの形は404
                want = parse_qs(urlparse(str(getattr(handler, "path", "") or "")).query, keep_blank_values=True).get("s", [None])[0]
                # ?s=<snap> があれば、そのコマだけ(入れ替わって無ければ404。別のコマの画像は返さない)。無ければ最新
                stg = self._snap_get(want) if want is not None else self._stages()
            idx = int(tail) if stg else -1
            if stg and 0 <= idx < len(stg["stages"]):
                _send(handler, 200, stg["stages"][idx]["data"], stg["stages"][idx]["ctype"])
            else:
                _send(handler, 404, b"", "text/plain; charset=utf-8")
        elif path in PATH_IMAGES:
            e = self._load(PATH_IMAGES[path])
            if e["code"] == 200:
                _send(handler, 200, e["data"], e["ctype"])
            else:
                _send(handler, 404, b"", "text/plain; charset=utf-8")
        else:
            _send(handler, 404, b"not found", "text/plain; charset=utf-8")
        return True


def _send(handler: Any, status: int, body: bytes, ctype: str) -> None:
    handler.send_response(status)
    handler.send_header("Content-Type", ctype)
    handler.send_header("Content-Length", str(len(body)))
    handler.send_header("Cache-Control", "no-store")
    handler.send_header("X-Content-Type-Options", "nosniff")
    handler.send_header("Referrer-Policy", "no-referrer")
    handler.send_header("Content-Security-Policy", _CSP)
    handler.end_headers()
    handler.wfile.write(body)


# 16:9の画面(1920x1080・1280x720など)に、スクロールなしで全部が入る。16:9でない画面でも、中の舞台(.stage)が16:9のまま小さくなり、黒帯が出る。
# 長さは --u(舞台の幅の1%。vw/vh の小さいほう基準)で決める。画像は object-fit: contain で、はみ出さない。
DEMO_HTML = """<!doctype html>
<html lang="ja">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>OCR読み取りデモ</title>
<style>
:root{--u:min(1vw,1.7778vh);--bg:#0b1512;--panel:#12221d;--line:#2a4a40;--fg:#eaf4ef;--mute:#9bb8ac;--acc:#5ad1a0;}
html,body{margin:0;width:100%;height:100%;overflow:hidden;background:#000;color:var(--fg);
  font-family:"Hiragino Sans","Yu Gothic","Noto Sans CJK JP","Meiryo",sans-serif;}
.stage{position:absolute;left:50%;top:50%;width:calc(var(--u)*100);height:calc(var(--u)*56.25);transform:translate(-50%,-50%);
  box-sizing:border-box;padding:calc(var(--u)*1.6);background:var(--bg);display:grid;
  grid-template-columns:minmax(0,2.3fr) minmax(0,1fr);grid-template-rows:auto minmax(0,1fr) auto;gap:calc(var(--u)*1.2);overflow:hidden;}
header{grid-column:1/3;display:flex;justify-content:space-between;align-items:baseline;min-width:0;}
h1{margin:0;font-size:calc(var(--u)*2.8);font-weight:700;letter-spacing:.02em;}
#stamp{font-size:calc(var(--u)*1.5);color:var(--mute);white-space:nowrap;}
.box{position:relative;min-width:0;min-height:0;background:var(--panel);border:1px solid var(--line);border-radius:calc(var(--u)*.8);
  overflow:hidden;display:flex;align-items:center;justify-content:center;}
.box img{display:block;max-width:100%;max-height:100%;width:100%;height:100%;object-fit:contain;}
.box img[hidden]{display:none;}
.ph{position:absolute;color:var(--mute);font-size:calc(var(--u)*1.8);text-align:center;padding:0 calc(var(--u)*1);}
.ph[hidden]{display:none;}
.side{min-width:0;min-height:0;display:grid;grid-template-rows:minmax(0,1.5fr) minmax(0,1fr);gap:calc(var(--u)*1.2);}
.side.one{grid-template-rows:minmax(0,1fr);}
.side.st{grid-template-rows:minmax(0,2.3fr) minmax(0,1fr);}
.side.one{grid-template-rows:minmax(0,1fr);}
.stage.sx{grid-template-columns:minmax(0,1.45fr) minmax(0,1fr);}
.stbox{flex-direction:column;align-items:stretch;justify-content:flex-start;padding:calc(var(--u)*.9) calc(var(--u)*1);box-sizing:border-box;gap:calc(var(--u)*.6);}
.sthead{display:flex;align-items:baseline;gap:calc(var(--u)*.9);min-width:0;}
#stNo{font-size:calc(var(--u)*1.3);color:var(--mute);white-space:nowrap;}
#stName{font-size:calc(var(--u)*2.1);color:var(--acc);white-space:nowrap;overflow:hidden;text-overflow:ellipsis;}
.stfigs{flex:1 1 0;min-height:0;display:flex;}
.fig{display:none;flex:1 1 0;min-width:0;min-height:0;margin:0;flex-direction:column;align-items:center;justify-content:center;gap:calc(var(--u)*.3);}
.fig.on{display:flex;}
.fimg{flex:1 1 0;min-height:0;width:100%;display:flex;align-items:center;justify-content:center;background:#0c1b16;border-radius:calc(var(--u)*.5);overflow:hidden;}
.fimg img{display:block;max-width:100%;max-height:100%;object-fit:contain;image-rendering:pixelated;}
.fig figcaption{display:none;font-size:calc(var(--u)*1.1);color:var(--mute);text-align:center;}
.big{font-size:calc(var(--u)*9);font-weight:700;color:var(--acc);font-variant-numeric:tabular-nums;line-height:1;}
.bigl{font-size:calc(var(--u)*1.6);color:var(--mute);}
#stDesc{font-size:calc(var(--u)*1.5);color:var(--fg);min-height:calc(var(--u)*3.6);}
#stBar{display:flex;gap:calc(var(--u)*.4);}
#stBar i{flex:1 1 0;height:calc(var(--u)*.5);background:var(--line);border-radius:calc(var(--u)*.3);overflow:hidden;position:relative;}
#stBar i.done{background:var(--acc);}
#stBar i.cur::after{content:"";position:absolute;left:0;top:0;bottom:0;width:100%;background:var(--acc);transform-origin:left;animation:fill 3.5s linear forwards;}
@keyframes fill{from{transform:scaleX(0);}to{transform:scaleX(1);}}
@media (prefers-reduced-motion:reduce){
  .stfigs{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));grid-auto-rows:minmax(0,1fr);gap:calc(var(--u)*.5);}
  .fig{display:flex;}
  .fig figcaption{display:block;}
  .big{font-size:calc(var(--u)*5);}
  .sthead,#stDesc,#stBar{display:none;}
}
.cap{position:absolute;left:calc(var(--u)*.8);top:calc(var(--u)*.5);font-size:calc(var(--u)*1.2);color:var(--mute);}
#rd{margin:0;padding:calc(var(--u)*1) calc(var(--u)*1.2);list-style:none;width:100%;box-sizing:border-box;align-self:stretch;
  display:flex;flex-direction:column;justify-content:center;gap:calc(var(--u)*.35);}
#rd li{display:flex;justify-content:space-between;font-size:calc(var(--u)*1.7);border-bottom:1px solid var(--line);padding-bottom:calc(var(--u)*.2);}
#rd li b{color:var(--acc);font-variant-numeric:tabular-nums;}
footer{grid-column:1/3;font-size:calc(var(--u)*1.3);color:var(--mute);}
#off{position:absolute;inset:0;display:none;align-items:center;justify-content:center;background:var(--bg);color:var(--mute);
  font-size:calc(var(--u)*3);z-index:2;}
#off.on{display:flex;}
</style>
</head>
<body>
<div class="stage" id="stageRoot">
  <header><h1>タブレットの画面を読み取っています</h1><span id="stamp">-</span></header>
  <div class="box" id="mainBox"><img id="mainImg" alt="OCRで読み取っているタブレットの画像" hidden><div class="ph" id="mainPh">画像を待っています</div></div>
  <div class="side" id="side">
    <div class="box stbox" id="stageBox" style="display:none">
      <div class="sthead"><span id="stNo"></span><b id="stName"></b></div>
      <div class="stfigs" id="stFigs"></div>
      <div id="stDesc"></div>
      <div id="stBar"></div>
    </div>
    <div class="box" id="sideBox"><span class="cap">認識に使っている画像</span><img id="sideImg" alt="認識に使っている画像" hidden><div class="ph" id="sidePh">画像を待っています</div></div>
    <div class="box"><ul id="rd"></ul></div>
  </div>
  <footer>読み取った数字は、自動で更新されます。</footer>
  <div id="off">展示デモは停止中です</div>
</div>
<script>
(function () {
  "use strict";
  var revs = { main: "", side: "" };
  var el = function (id) { return document.getElementById(id); };
  function setImg(kind, info) {
    var img = el(kind + "Img"), ph = el(kind + "Ph");
    if (!info) { img.hidden = true; ph.hidden = false; revs[kind] = ""; return; }
    if (revs[kind] !== info.rev) {
      revs[kind] = info.rev;
      img.src = "/demo/img/" + kind + "?v=" + encodeURIComponent(info.rev);
    }
  }
  function bindImg(k) {
    var img = el(k + "Img");
    img.onload = function () { img.hidden = false; el(k + "Ph").hidden = true; };
    img.onerror = function () { img.hidden = true; el(k + "Ph").hidden = false; revs[k] = ""; };
  }
  bindImg("main"); bindImg("side");
  var STEP_MS = 3500, LOAD_TIMEOUT_MS = 8000;
  var reduce = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  var stN = 0, stIdx = 0, stTimer = null, stInfo = [];
  var shownSnap = "", loadingSnap = "", loadGen = 0;
  /* 1コマ(snap)の画像は、左の映像(1段目)も右の各段階も、画面に出ていない img にぜんぶ読み込んでから、
     まとめて差し替える(commitSnap)。読み込みに失敗したら、前のコマのまま(欠けた画像を出さない)。 */
  function makeImg(src, alt) { var im = document.createElement("img"); im.alt = alt; im.src = src; return im; }
  function loadSnap(d) {
    var list = d.stages, snap = d.snap, gen = ++loadGen;
    loadingSnap = snap;
    var q = "?s=" + encodeURIComponent(snap), imgs = [];
    var mainImg = makeImg("/demo/img/stage/0" + q, "OCRで読み取っているタブレットの画像");
    mainImg.id = "mainImg";
    imgs.push(mainImg);
    var figImgs = list.map(function (s, i) { var im = makeImg("/demo/img/stage/" + i + q, s.name); imgs.push(im); return im; });
    var left = imgs.length, failed = false;
    function done() {
      if (gen !== loadGen) return;
      if (failed) { loadingSnap = ""; return; }
      loadingSnap = "";
      commitSnap(d, mainImg, figImgs);
    }
    imgs.forEach(function (im) {
      var fin = function (ok) {
        if (!ok) failed = true;
        if (--left === 0) done();
      };
      var settled = false;
      var once = function (ok) { if (!settled) { settled = true; fin(ok); } };
      im.onload = function () {
        if (im.decode) im.decode().then(function () { once(true); }, function () { once(true); }); else once(true);
      };
      im.onerror = function () { once(false); };
    });
    setTimeout(function () { if (gen === loadGen && loadingSnap === snap) { loadGen++; loadingSnap = ""; } }, LOAD_TIMEOUT_MS);
  }
  function commitSnap(d, mainImg, figImgs) {
    var list = d.stages, figs = el("stFigs"), bar = el("stBar"), r = d.result || {};
    var oldMain = el("mainImg");
    oldMain.parentNode.replaceChild(mainImg, oldMain);
    bindImg("main");
    revs.main = "";
    el("mainPh").hidden = true;
    while (figs.firstChild) figs.removeChild(figs.firstChild);
    stInfo = [];
    list.forEach(function (s, i) {
      var f = document.createElement("figure"), box = document.createElement("div"), c = document.createElement("figcaption");
      f.className = "fig"; box.className = "fimg";
      c.textContent = (i + 1) + ". " + s.name;
      box.appendChild(figImgs[i]); f.appendChild(box); f.appendChild(c); figs.appendChild(f);
      stInfo.push({ name: s.name, desc: s.desc });
    });
    var rf = document.createElement("figure"), big = document.createElement("div"), rl = document.createElement("div"), rc = document.createElement("figcaption");
    rf.className = "fig"; big.className = "big"; big.id = "stVal"; rl.className = "bigl"; rl.id = "stLab";
    rc.textContent = (list.length + 1) + ". 読み取り";
    big.textContent = r.value === null || r.value === undefined ? "?" : r.value;
    rl.textContent = r.label || "";
    rf.appendChild(big); rf.appendChild(rl); rf.appendChild(rc); figs.appendChild(rf);
    stInfo.push({ name: "読み取り", desc: "数字の形から、何の数字かを判定します。" });
    var n = list.length + 1;
    if (n !== stN) {
      stN = n;
      while (bar.firstChild) bar.removeChild(bar.firstChild);
      for (var k = 0; k < stN; k++) bar.appendChild(document.createElement("i"));
    }
    if (stIdx >= stN) stIdx = 0;
    shownSnap = d.snap;
    showStep(stIdx);
    var at = d.images && d.images.main && d.images.main.at ? new Date(d.images.main.at * 1000) : null;
    el("stamp").textContent = at ? "更新 " + pad(at.getHours()) + ":" + pad(at.getMinutes()) + ":" + pad(at.getSeconds()) : "-";
    if (!reduce && !stTimer) stTimer = setInterval(function () { if (stN) showStep((stIdx + 1) % stN); }, STEP_MS);
    layout(lastD);
  }
  function showStep(i) {
    stIdx = i;
    var figs = el("stFigs").children, bar = el("stBar").children;
    for (var k = 0; k < figs.length; k++) {
      figs[k].className = "fig" + (k === i ? " on" : "");
      bar[k].className = reduce ? "" : (k < i ? "done" : (k === i ? "cur" : ""));
    }
    el("stNo").textContent = "手順 " + (i + 1) + " / " + stN;
    el("stName").textContent = stInfo[i].name;
    el("stDesc").textContent = stInfo[i].desc;
  }
  function pad(n) { return (n < 10 ? "0" : "") + n; }
  var lastD = null;
  function layout(d) {
    if (!d) return;
    var imgs = d.images || {};
    var hasSt = !!shownSnap && (d.stages || []).length > 0, hasRd = (d.readings || []).length > 0;
    var sideShown = ("side" in imgs) && !hasSt;
    el("sideBox").style.display = sideShown ? "" : "none";
    el("stageBox").style.display = hasSt ? "" : "none";
    el("side").className = "side" + (hasSt ? " st" : "") + ((hasSt || sideShown) && hasRd ? "" : " one");
    el("stageRoot").className = "stage" + (hasSt ? " sx" : "");
    var showSide = ("side" in imgs) || hasRd || hasSt;
    el("side").style.display = showSide ? "" : "none";
    el("mainBox").style.gridColumn = showSide ? "" : "1 / 3";
  }
  function render(d) {
    el("off").className = "";
    lastD = d;
    var imgs = d.images || {};
    var snapMode = (d.stages || []).length > 0 && !!d.snap;
    if (snapMode) {
      if (d.snap !== shownSnap && !loadingSnap) loadSnap(d);
    } else {
      shownSnap = ""; loadingSnap = ""; loadGen++;
      setImg("main", imgs.main || null);
      if ("side" in imgs) setImg("side", imgs.side || null);
      var at = imgs.main && imgs.main.at ? new Date(imgs.main.at * 1000) : null;
      el("stamp").textContent = at ? "更新 " + pad(at.getHours()) + ":" + pad(at.getMinutes()) + ":" + pad(at.getSeconds()) : "-";
    }
    layout(d);
    var ul = el("rd");
    while (ul.firstChild) ul.removeChild(ul.firstChild);
    (d.readings || []).forEach(function (r) {
      var li = document.createElement("li"), a = document.createElement("span"), b = document.createElement("b");
      a.textContent = r.label; b.textContent = r.value; li.appendChild(a); li.appendChild(b); ul.appendChild(li);
    });
    ul.parentNode.style.display = (d.readings || []).length ? "" : "none";
  }
  function tick() {
    fetch("/demo/api/state", { cache: "no-store" }).then(function (res) {
      if (!res.ok) { el("off").className = "on"; return null; }
      return res.json();
    }).then(function (d) { if (d) render(d); }).catch(function () { /* 次の周期で再試行 */ });
  }
  tick();
  setInterval(tick, 2000);
})();
</script>
</body>
</html>
"""
