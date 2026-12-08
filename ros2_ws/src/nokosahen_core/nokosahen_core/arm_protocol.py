"""アーム(Arduino Uno, arm_unified ファーム)とのシリアルプロトコル v2(v1互換)の純粋関数。

副作用なし・ROSもpyserialも使わない。ホスト→Uno は ASCII 1行(改行終わり)、
Uno→ホスト は応答(OK/ERR/PONG)・状態行(ST)・イベント(EVT)・BOOT・コメント(# )。
"""
from __future__ import annotations

import math
from typing import Optional

NL = chr(10)
MAX_LINE = 512  # 受信行の最大長(これを超えた行は捨てる)。v2のST行は約330文字

STATES = ("IDLE", "RUN", "PAUSE", "HOMING_SEEK", "HOMING_BACKOFF", "READY", "MOVING", "JOG", "ERROR")

_INT_KEYS = ("pwm", "cnt", "bounces", "wd", "rpwm", "rbounces", "lspeed", "rspeed", "altcycles", "altpause", "proto")
_FLOAT_KEYS = ("ang",)
_BOOL_KEYS = ("home", "far", "homed", "rhome", "rfar", "ldirinv", "rdirinv")


def classify_line(line) -> str:
    """ST/OK/ERR/EVT/PONG/BOOT/COMMENT/UNKNOWN のどれか。"""
    if not isinstance(line, str):
        return "UNKNOWN"
    s = line.strip()
    if not s:
        return "UNKNOWN"
    if s.startswith("#"):
        return "COMMENT"
    head = s.split(None, 1)[0]
    if head in ("ST", "OK", "ERR", "EVT", "PONG", "BOOT"):
        return head
    return "UNKNOWN"


def line_rest(line: str) -> str:
    """先頭の語(ST/OK など)を除いた残り。"""
    parts = line.strip().split(None, 1)
    return parts[1] if len(parts) > 1 else ""


def parse_status_line(line) -> Optional[dict]:
    """`ST k=v k=v ...` を辞書にする。型: pwm/cnt/bounces/wd=int, ang=float, home/far/homed=bool。
    欠けたキーは辞書に入らない。ST行でない・値が不正(型変換できない・非有限・0/1以外)なら None。"""
    if classify_line(line) != "ST":
        return None
    out: dict = {}
    for tok in line_rest(line).split():
        if "=" not in tok:
            return None
        k, v = tok.split("=", 1)
        if not k or v == "":
            return None
        try:
            if k in _INT_KEYS:
                out[k] = int(v)
            elif k in _FLOAT_KEYS:
                f = float(v)
                if not math.isfinite(f):
                    return None
                out[k] = f
            elif k in _BOOL_KEYS:
                if v not in ("0", "1"):
                    return None
                out[k] = v == "1"
            else:
                out[k] = v
        except ValueError:
            return None
    return out or None


def _is_int(v) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def parse_proto(line) -> Optional[int]:
    """PONG/BOOT 行の proto=N を整数で返す。無い・不正なら None。"""
    if classify_line(line) not in ("PONG", "BOOT"):
        return None
    for tok in line_rest(line).split():
        if tok.startswith("proto="):
            try:
                n = int(tok[6:])
            except ValueError:
                return None
            return n if n >= 1 else None
    return None


def _target(cmd, allowed, default) -> Optional[str]:
    """target を大文字にして返す。省略なら default。不正なら None。"""
    t = cmd.get("target", default)
    if not isinstance(t, str):
        return None
    t = t.strip().upper()
    return t if t in allowed else None


def validate_command(cmd) -> Optional[str]:
    """OKなら None、拒否理由なら文字列。"""
    if not isinstance(cmd, dict):
        return "command is not an object"
    c = cmd.get("cmd")
    if c == "start":
        return None if _target(cmd, ("L", "R", "ALT"), "L") else "target must be L, R or ALT"
    if c == "stop":
        return None if _target(cmd, ("L", "R", "ALL"), "ALL") else "target must be L, R or ALL"
    if c in ("home", "save", "load", "defaults"):
        return None
    if c == "goto":
        d = cmd.get("deg")
        if isinstance(d, bool) or not isinstance(d, (int, float)) or not math.isfinite(d):
            return "deg must be a finite number"
        return None
    if c == "jog":
        if _target(cmd, ("L", "R"), "L") is None:
            return "target must be L or R"
        return None if cmd.get("dir") in ("+", "-") else "dir must be '+' or '-'"
    if c == "speed":
        if _target(cmd, ("L", "R"), "L") is None:
            return "target must be L or R"
        p = cmd.get("pwm")
        return None if _is_int(p) and 0 <= p <= 255 else "pwm must be an integer 0..255"
    if c == "dirinv":
        if _target(cmd, ("L", "R"), "L") is None:
            return "target must be L or R"
        return None if isinstance(cmd.get("value"), bool) else "value must be true or false"
    if c == "altpause":
        m = cmd.get("ms")
        return None if _is_int(m) and 0 <= m <= 5000 else "ms must be an integer 0..5000"
    if c == "mode":
        m = cmd.get("mode")
        return None if isinstance(m, str) and m.lower() in ("bounce", "mech") else "mode must be bounce or mech"
    return f"unknown cmd: {c!r}"


def build_command(cmd) -> Optional[str]:
    """JSONの辞書を Uno へ送る1行(末尾改行)にする。検証に通らなければ None。
    start/speed/jog/dirinv は target 省略時は付けない(Uno側の既定=L)。stop は省略時 ALL を明示する。"""
    if validate_command(cmd) is not None:
        return None
    return _build_body(cmd) + NL


def _build_body(cmd) -> str:
    c = cmd["cmd"]
    if c == "stop":
        return f"STOP {_target(cmd, ('L', 'R', 'ALL'), 'ALL')}"
    if c == "start":
        return f"START {_target(cmd, ('L', 'R', 'ALT'), 'L')}" if "target" in cmd else "START"
    if c in ("home", "save", "load", "defaults"):
        return c.upper()
    if c == "goto":
        return f"GOTO {float(cmd['deg']):.2f}"
    t = (_target(cmd, ("L", "R"), "L") + " ") if "target" in cmd else ""
    if c == "jog":
        return f"JOG {t}{cmd['dir']}"
    if c == "speed":
        return f"SPEED {t}{cmd['pwm']}"
    if c == "dirinv":
        return f"DIRINV {t or 'L '}{1 if cmd['value'] else 0}"
    if c == "altpause":
        return f"ALTPAUSE {cmd['ms']}"
    return f"MODE {cmd['mode'].upper()}"
