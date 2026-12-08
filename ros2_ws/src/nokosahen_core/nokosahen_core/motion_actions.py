"""頭の動き(お辞儀・左右を見る)と、移動中の腕ふりの設定・判定(純Python、ROS非依存)。

【2026-12-01追加】管理画面の「頭(首)」「腕(モーター)」カードの設定と、behavior_director が同じ値を使うための部品。

- 設定ファイル `~/.nokosahen_motion_actions.json`(秘密ではない。再起動をまたいで残る)
    {"version": 1, "head_action": "none", "arm_swing_straight": false, "arm_swing_turn": false}
  管理画面(MotionActionsStore.update)が書き、behavior_director が読む(同じファイル=二重管理しない)。
  ファイルが無い・不正なら既定(すべてOFF/none)。
- head_action: "none"(動かさない) / "bow"(お辞儀だけ) / "look"(左右を見回すだけ) / "greet"(左右を見てお辞儀)。
  director が、呼びかけ(発話の依頼)を出す場面で、人がいるとき1回だけ /nokosahen/head/command に出す。
- 腕ふり: 実際の速度(/odom)から 直進 / 旋回 / 停止 を判定し(classify_motion + MotionTracker。しきい値にヒステリシスと短い遅延)、
  直進中(arm_swing_straight)に左右交互で振る。旋回中(arm_swing_turn)は、直進中の腕ふりがONのときだけ意味を持つ。
  緊急停止中・停止中・データが古いときは止める。
"""
from __future__ import annotations

import json
import math
import os
import shutil
import tempfile
import threading
from typing import Any, Dict, List, Optional, Tuple

DEFAULT_FILE = "~/.nokosahen_motion_actions.json"
FILE_VERSION = 1
HEAD_ACTIONS = ("none", "bow", "look", "greet")
BOOL_KEYS = ("arm_swing_straight", "arm_swing_turn")
KEYS = ("head_action",) + BOOL_KEYS
DEFAULTS: Dict[str, Any] = {"head_action": "none", "arm_swing_straight": False, "arm_swing_turn": False}

ARM_COMMAND_TOPIC = "/nokosahen/arm/command"
HEAD_COMMAND_TOPIC = "/nokosahen/head/command"

# --- 動きの判定のしきい値(m/s, rad/s, 秒)。ヒステリシス: いまの状態を保つ側は緩い値を使う ---
V_ON = 0.08          # これ以上の前後速度で「進んでいる」(始まり)
V_OFF = 0.04         # 直進中は、これを下回るまで「進んでいる」を保つ
W_ON = 0.25          # これ以上の角速度で「旋回」(始まり。その場の旋回)
W_OFF = 0.12         # 旋回中は、これを下回るまで「旋回」を保つ
W_ARC = 0.60         # 進みながらでも、角速度がこれ以上なら「旋回」(急なカーブ)
CONFIRM_SEC = 0.6    # 直進/旋回に変わるのに、同じ判定が続く必要がある時間
STOP_CONFIRM_SEC = 1.0  # 停止に変わるのに必要な時間(一瞬の減速・停止でちらつかせない)
STALE_SEC = 1.0      # 速度データがこれより古ければ、すぐ「停止」(腕を止める)

ARM_START_ALT = {"cmd": "start", "target": "ALT"}
ARM_STOP_ALL = {"cmd": "stop", "target": "ALL"}


# ------------------------------------------------------------------ 設定の検証
def validate_settings(doc: Any, partial: bool = True) -> Tuple[Optional[Dict[str, Any]], List[str]]:
    """(正規化したdict, エラー一覧)。未知キーはエラー。型は厳密(boolは true/false のみ)。partial=False なら全キー必須。"""
    if not isinstance(doc, dict):
        return None, ["設定はJSONオブジェクトにしてください"]
    errors: List[str] = []
    clean: Dict[str, Any] = {}
    for k in doc:
        if k not in KEYS and k not in ("version", "description"):
            errors.append(f"未知のキー: {k}")
    for k in KEYS:
        if k not in doc:
            if not partial:
                errors.append(f"{k} がありません")
            continue
        v = doc[k]
        if k == "head_action":
            if not isinstance(v, str) or v not in HEAD_ACTIONS:
                errors.append("head_action は none / bow / look / greet のどれかです")
            else:
                clean[k] = v
        elif not isinstance(v, bool):
            errors.append(f"{k} は true か false で指定してください")
        else:
            clean[k] = v
    if errors:
        return None, errors
    return clean, []


def _reject_constant(name: str):
    raise ValueError(f"JSONに{name}(NaN/Infinity)は使えません")


class MotionActionsStore:
    """設定ファイルの読み書き(スレッドセーフ)。管理画面と behavior_director の両方がこれを使う(同じ値を指す)。"""

    def __init__(self, path: str = DEFAULT_FILE) -> None:
        self.path = os.path.expanduser(path or DEFAULT_FILE)
        self._lock = threading.Lock()
        self._sig: Optional[Tuple[int, int]] = None
        self._cached: Dict[str, Any] = dict(DEFAULTS)
        self._cached_error = ""

    def _load_locked(self) -> Tuple[Dict[str, Any], str]:
        """(設定, エラー文)。変更がなければキャッシュを返す。不正なら既定に戻す(エラー文つき)。"""
        try:
            st = os.stat(self.path)
            sig = (st.st_mtime_ns, st.st_size)
        except OSError:
            self._sig = None
            self._cached, self._cached_error = dict(DEFAULTS), ""
            return dict(self._cached), ""
        if sig == self._sig:
            return dict(self._cached), self._cached_error
        self._sig = sig
        try:
            with open(self.path, "r", encoding="utf-8") as f:
                doc = json.loads(f.read(65536), parse_constant=_reject_constant)
        except (OSError, ValueError) as exc:
            self._cached, self._cached_error = dict(DEFAULTS), f"設定ファイルを読めません(既定を使います): {exc}"
            return dict(self._cached), self._cached_error
        clean, errors = validate_settings(doc, partial=True)
        if clean is None:
            self._cached, self._cached_error = dict(DEFAULTS), "設定ファイルが不正です(既定を使います): " + " / ".join(errors)
            return dict(self._cached), self._cached_error
        self._cached, self._cached_error = {**DEFAULTS, **clean}, ""
        return dict(self._cached), ""

    def load(self) -> Dict[str, Any]:
        """有効な設定(足りないキーは既定)。例外は投げない。"""
        with self._lock:
            return self._load_locked()[0]

    def status(self) -> Dict[str, Any]:
        with self._lock:
            s, err = self._load_locked()
        out = dict(s)
        out["valid"] = not err
        out["errors"] = [err] if err else []
        out["head_actions"] = list(HEAD_ACTIONS)
        return out

    def update(self, patch: Any) -> Dict[str, Any]:
        """一部のキーだけ変えて保存する。結果dict(ok/kind/errors/settings)を返し、例外は投げない。"""
        clean, errors = validate_settings(patch, partial=True)
        if clean is None:
            return {"ok": False, "kind": "invalid", "errors": errors}
        if not clean:
            return {"ok": False, "kind": "invalid", "errors": ["変える項目がありません"]}
        with self._lock:
            merged = {**self._load_locked()[0], **clean}
            doc = {"version": FILE_VERSION, **merged}
            text = json.dumps(doc, ensure_ascii=False, indent=2) + "\n"
            directory = os.path.dirname(self.path) or "."
            tmp_path = None
            try:
                os.makedirs(directory, exist_ok=True)
                fd, tmp_path = tempfile.mkstemp(prefix=".nokosahen_motion_", suffix=".tmp", dir=directory)
                with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as f:
                    f.write(text)
                    f.flush()
                    os.fsync(f.fileno())
                if os.path.exists(self.path):
                    shutil.copy2(self.path, self.path + ".bak")
                os.replace(tmp_path, self.path)
                tmp_path = None
            except OSError as exc:
                return {"ok": False, "kind": "io", "errors": [f"ファイルを書き込めませんでした(元のファイルは変更されていません): {exc}"]}
            finally:
                if tmp_path:
                    try:
                        os.remove(tmp_path)
                    except OSError:
                        pass
            self._sig = None  # 次の読み込みで確実に読み直す
        return {"ok": True, "kind": None, "errors": [], "settings": merged}


# ------------------------------------------------------------------ 頭
def head_command_for(action: Any) -> Optional[Dict[str, str]]:
    """head_action に対応する /nokosahen/head/command の中身。none・不明は None(出さない)。"""
    if isinstance(action, str) and action in HEAD_ACTIONS and action != "none":
        return {"cmd": action}
    return None


# ------------------------------------------------------------------ 動きの判定
def _finite(*vals: Any) -> bool:
    return all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in vals)


def classify_motion(vx: Any, wz: Any, prev: str = "stop") -> str:
    """瞬間の速度から "straight"(直進) / "turn"(旋回) / "stop"(停止)。prev は直前の判定(ヒステリシス用)。
    前後どちらへ進んでも(後退も)直進。進みながらでも角速度が W_ARC 以上なら旋回。数値でない・非有限は停止。"""
    if not _finite(vx, wz):
        return "stop"
    v, w = abs(float(vx)), abs(float(wz))
    v_thr = V_OFF if prev == "straight" else V_ON
    w_thr = W_OFF if prev == "turn" else W_ON
    arc_thr = W_ARC * (1.25 if prev == "straight" else (0.8 if prev == "turn" else 1.0))
    if v >= v_thr:
        return "turn" if w >= arc_thr else "straight"
    if w >= w_thr:
        return "turn"
    return "stop"


class MotionTracker:
    """classify_motion に短い遅延(CONFIRM_SEC / STOP_CONFIRM_SEC)を加えて、ちらつきを防ぐ。時刻は呼び出し側が渡す(テストしやすい)。"""

    def __init__(self) -> None:
        self.state = "stop"
        self._cand: Optional[str] = None
        self._since = 0.0

    def update(self, now: float, vx: Any, wz: Any, fresh: bool = True) -> str:
        if not fresh:  # データが古い・無い: 安全側で即停止
            self.state, self._cand = "stop", None
            return self.state
        raw = classify_motion(vx, wz, self.state)
        if raw == self.state:
            self._cand = None
            return self.state
        if self._cand != raw:
            self._cand, self._since = raw, now
        need = STOP_CONFIRM_SEC if raw == "stop" else CONFIRM_SEC
        if now - self._since >= need:
            self.state, self._cand = raw, None
        return self.state


class ArmSwingPlanner:
    """判定結果と設定から、腕へ出すコマンド(開始=左右交互 / 全部止める)を、状態が変わったときだけ返す。"""

    def __init__(self) -> None:
        self.swinging = False

    @staticmethod
    def wanted(motion: str, settings: Dict[str, Any], estop: bool) -> bool:
        if estop or not settings.get("arm_swing_straight", False):
            return False  # 直進中の腕ふりがOFFなら、旋回中の設定は意味を持たない
        if motion == "straight":
            return True
        return motion == "turn" and bool(settings.get("arm_swing_turn", False))

    def step(self, motion: str, settings: Dict[str, Any], estop: bool) -> List[Dict[str, str]]:
        want = self.wanted(motion, settings, estop)
        if want == self.swinging:
            return []
        self.swinging = want
        return [dict(ARM_START_ALT if want else ARM_STOP_ALL)]
