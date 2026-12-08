"""iPad表示(/display)に来る端末の名簿(純Python、ROS非依存)。2026-12-01。

iPadは、ブラウザ側(localStorage)に持たせたランダムな端末IDを、状態を読みに来るたびに送る。ここは、そのIDに「来た順の番号(1台目、2台目…)」
「名前(任意。例: 入口)」「その端末だけの表示モード(未指定=全体に合わせる)」を結びつけて覚える。

- 登録できるのは、ログイン済みの端末が送った、形の正しいIDだけ(呼び出し元の display_routes が確認する。ここは形も検査する)。
- 番号は、使われていない最小の正の整数(1台目を消すと、次に来た端末が1台目になる)。再起動をまたいで、IDと番号・名前・個別モードをファイルに残す
  (秘密ではない設定。他のモード・自動切替の保存ファイルと同じ流儀で、一時ファイルに書いてから置き換える。書けなくてもメモリ上で動く)。
- 台数の上限(既定8台)を超えて新しい端末が来たら、最後に見た時刻がいちばん古い端末を名簿から外す。
- 最後に見た時刻の更新は、ファイルには書かない(毎秒書かない。登録・名前・モード・削除のときだけ書く)。
"""
from __future__ import annotations

import json
import os
import re
import tempfile
import threading
import time
import unicodedata
from typing import Any, Callable, Dict, List, Optional, Tuple

DEFAULT_DEVICES_FILE = "~/.nokosahen_display_devices.json"
MAX_DEVICES = 8
MAX_NAME = 20
STALE_S = 300.0          # この秒数、状態を読みに来ていない端末は「古い」(一覧では薄く出す)
ACTIVE_S = 15.0          # この秒数以内なら「接続中」(DisplayHub.CLIENT_ACTIVE_S と同じ)
_ID_RE = re.compile(r"^[A-Za-z0-9_-]{16,64}$")


def valid_device_id(value: Any) -> bool:
    """端末IDの形(英数字と - _ だけ、16〜64文字)。"""
    return isinstance(value, str) and _ID_RE.fullmatch(value) is not None


def validate_device_name(name: Any) -> Tuple[Optional[str], str]:
    """名前の検証。(整えた名前, エラー)。前後の空白を除き、0〜20字(空=名前なし)、制御文字・改行・書式文字は不可。"""
    if not isinstance(name, str):
        return None, "名前は文字で入力してください"
    n = name.strip()
    if len(n) > MAX_NAME:
        return None, f"名前は{MAX_NAME}文字までです"
    for ch in n:
        cat = unicodedata.category(ch)
        if cat.startswith("C") or cat in ("Zl", "Zp"):
            return None, "名前に使えない文字(制御文字・改行など)が含まれています"
    return n, ""


def device_label(n: int) -> str:
    return f"{n}台目"


class DisplayDevices:
    """端末の名簿。スレッドセーフ。modes は、個別に指定できる表示モードの一覧(DisplayHub.MODES)。"""

    def __init__(self, path: Optional[str] = None, modes: Tuple[str, ...] = (), max_devices: int = MAX_DEVICES,
                 clock: Callable[[], float] = time.monotonic, wall: Callable[[], float] = time.time,
                 logger: Any = None) -> None:
        self._path = os.path.expanduser(path) if path else None
        self._modes = tuple(modes)
        self._max = max(1, int(max_devices))
        self._clock = clock
        self._wall = wall
        self._logger = logger
        self._lock = threading.RLock()
        # id -> {"n","name","mode","first","seen"(clock基準。起動後に読んだ時刻、または保存ファイルの値から換算)}
        self._devs: Dict[str, Dict[str, Any]] = {}
        self._load()

    @property
    def max_devices(self) -> int:
        return self._max

    # --- ログ・永続化 ---
    def _log(self, level: str, text: str) -> None:
        fn = getattr(self._logger, level, None) if self._logger is not None else None
        if fn is not None:
            try:
                fn(text)
            except Exception:  # noqa: BLE001
                pass

    def _load(self) -> None:
        if not self._path:
            return
        try:
            with open(self._path, "r", encoding="utf-8") as f:
                raw = json.load(f)
        except (OSError, ValueError):
            return
        items = raw.get("devices") if isinstance(raw, dict) else None
        if not isinstance(items, list):
            return
        now_c, now_w = self._clock(), self._wall()
        used = set()
        for it in items:
            if not isinstance(it, dict) or len(self._devs) >= self._max:
                continue
            did, n = it.get("id"), it.get("n")
            if not valid_device_id(did) or did in self._devs or isinstance(n, bool) or not isinstance(n, int) \
                    or n < 1 or n > 999 or n in used:
                continue
            name, _err = validate_device_name(it.get("name", ""))
            mode = it.get("mode")
            if mode is not None and mode not in self._modes:
                mode = None
            seen_w = it.get("seen")
            age = max(0.0, now_w - seen_w) if isinstance(seen_w, (int, float)) and not isinstance(seen_w, bool) else STALE_S * 100
            used.add(n)
            self._devs[did] = {"n": n, "name": name or "", "mode": mode, "seen": now_c - age,
                               "first": it.get("first") if isinstance(it.get("first"), (int, float)) else now_w}

    def _save_locked(self) -> None:
        if not self._path:
            return
        now_c, now_w = self._clock(), self._wall()
        items = [{"id": did, "n": d["n"], "name": d["name"], "mode": d["mode"], "first": d["first"],
                  "seen": round(now_w - max(0.0, now_c - d["seen"]), 1)} for did, d in sorted(self._devs.items(), key=lambda kv: kv[1]["n"])]
        try:
            d = os.path.dirname(self._path) or "."
            os.makedirs(d, exist_ok=True)
            fd, tmp = tempfile.mkstemp(prefix=".nokosahen_dispdev_", suffix=".tmp", dir=d)
            with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as f:
                json.dump({"version": 1, "devices": items}, f, ensure_ascii=False)
                f.write("\n")
            os.replace(tmp, self._path)
        except OSError as exc:  # 保存できなくてもメモリ上で動く(再起動後に番号が振り直しになるだけ)
            self._log("warn", f"表示端末の名簿を保存できませんでした: {exc}")

    # --- 登録・参照 ---
    def _free_number_locked(self) -> int:
        used = {d["n"] for d in self._devs.values()}
        n = 1
        while n in used:
            n += 1
        return n

    def touch(self, dev_id: Any) -> Optional[Dict[str, Any]]:
        """端末が状態を読みに来た。未登録なら登録する(上限を超えるなら、最後に見た時刻がいちばん古い端末を外す)。
        不正なIDは登録せず None。戻り値は端末の情報(コピー)。"""
        if not valid_device_id(dev_id):
            return None
        with self._lock:
            now = self._clock()
            d = self._devs.get(dev_id)
            if d is None:
                if len(self._devs) >= self._max:
                    oldest = min(self._devs, key=lambda k: self._devs[k]["seen"])
                    gone = self._devs.pop(oldest)
                    self._log("info", f"表示端末が上限({self._max}台)を超えたため、{device_label(gone['n'])}を名簿から外しました")
                d = {"n": self._free_number_locked(), "name": "", "mode": None, "seen": now, "first": self._wall()}
                self._devs[dev_id] = d
                self._log("info", f"表示端末を登録しました: {device_label(d['n'])}")
                self._save_locked()
            else:
                d["seen"] = now
            return self._public(dev_id, d, now)

    def get(self, dev_id: Any) -> Optional[Dict[str, Any]]:
        """登録済みの端末の情報(登録も、最後に見た時刻の更新もしない)。"""
        if not valid_device_id(dev_id):
            return None
        with self._lock:
            d = self._devs.get(dev_id)
            return self._public(dev_id, d, self._clock()) if d is not None else None

    def _public(self, dev_id: str, d: Dict[str, Any], now: float) -> Dict[str, Any]:
        age = max(0.0, now - d["seen"])
        return {"id": dev_id, "n": d["n"], "label": device_label(d["n"]), "name": d["name"], "mode": d["mode"],
                "last_seen_age_s": round(age, 1), "connected": age <= ACTIVE_S, "stale": age > STALE_S}

    def snapshot(self) -> List[Dict[str, Any]]:
        with self._lock:
            now = self._clock()
            return [self._public(k, d, now) for k, d in sorted(self._devs.items(), key=lambda kv: kv[1]["n"])]

    def modes_in_use(self) -> set:
        """いま接続中(ACTIVE_S 以内)の端末が個別に指定しているモードの集まり。"""
        with self._lock:
            now = self._clock()
            return {d["mode"] for d in self._devs.values() if d["mode"] and now - d["seen"] <= ACTIVE_S}

    # --- 変更(管理画面から。呼び出し元が権限を確認済みの前提) ---
    def set_name(self, dev_id: Any, name: Any) -> Tuple[bool, str]:
        n, err = validate_device_name(name)
        if n is None:
            return False, err
        with self._lock:
            d = self._devs.get(dev_id) if valid_device_id(dev_id) else None
            if d is None:
                return False, "その端末は名簿にありません(古い端末として外された可能性があります)"
            d["name"] = n
            self._save_locked()
        return True, ""

    def set_mode(self, dev_id: Any, mode: Optional[str]) -> Tuple[bool, str]:
        """mode=None は「全体に合わせる」。それ以外は個別に指定できるモードのどれか。"""
        if mode is not None and mode not in self._modes:
            return False, "modeが不正です"
        with self._lock:
            d = self._devs.get(dev_id) if valid_device_id(dev_id) else None
            if d is None:
                return False, "その端末は名簿にありません(古い端末として外された可能性があります)"
            d["mode"] = mode
            self._save_locked()
        return True, ""

    def delete(self, dev_id: Any) -> Tuple[bool, str]:
        """名簿から外す(その端末がまた来れば、新しい端末として登録される)。"""
        with self._lock:
            if not valid_device_id(dev_id) or dev_id not in self._devs:
                return False, "その端末は名簿にありません"
            self._devs.pop(dev_id)
            self._save_locked()
        return True, ""
