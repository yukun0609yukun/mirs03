"""頭(首)のモーター(Arduino Uno 2台: 主=Jetsonにつなぐ側、従=I2C)とのシリアルプロトコルの純粋関数。

副作用なし・ROSもpyserialも使わない。ファームは hardware_tests/i2c_test/i2c_master_bridge の「主」。
ホスト→主 は ASCII 1行(改行終わり、最大30文字)。
  A <cmd> = 主のモーターA(お辞儀方向。FT=のけぞる向き、RT=お辞儀)
  B <cmd> = 従のモーターB(左右。FT=左、RT=右)
  cmd: S / SP <0..255>(A は SPF=のけぞり・SPR=お辞儀だけ) / FT <秒> / RT <秒>(秒は 0.1〜30.0、小数1桁。自動停止)
  GREET(左右を見てお辞儀)、BOW(お辞儀だけ)、LOOK(左右を見回すだけ)、GS(動作中断+AとB停止)、AP / BP(状態表示)
連続運転(F / R / + / -)は、PCの見張り(AP の途絶 1.5 秒で停止)が要るので、ここでは組み立てない。

主→ホスト は AST / BST(状態)、AOK / BOK、AEND / AWD、AERR / BERR、GSTART / GSTEP / GEND / GERR など。
"""
from __future__ import annotations

import math
from typing import Optional

NL = chr(10)
MAX_LINE = 256            # 受信行の最大長(これを超えた行は捨てる)
SEC_MIN, SEC_MAX = 0.1, 30.0   # ファームが受け付ける秒数
MOTORS = ("A", "B")
DEFAULT_PWM = {"A": 40, "B": 35}   # A は のけぞり(F)の既定。お辞儀(R)の既定は DEFAULT_PWM_A_REV。ファームの HEAD_SPEED_DEFAULT_FWD/REV と同じ値(のけぞり=40、お辞儀=20)
DEFAULT_PWM_A_REV = 20
SPEED_DIRS = ("F", "R")   # speed の dir(任意。A のみ。F=のけぞり=A SPF、R=お辞儀=A SPR。省略=両方向=A SP)
# 上の既定は、主のファームの既定の速度(あいさつの最中は、ファームがシーケンス用の値にして、終わりに元へ戻す)
CMDS = ("greet", "bow", "look", "stop", "move", "speed", "poll")
SEQUENCE_CMDS = ("greet", "bow", "look")   # 主の中の一連の動き(動作中は二重起動しない)

# 主が出す行の先頭語(これ以外は無視)
KINDS = ("AST", "BST", "AOK", "BOK", "AEND", "AWD", "AERR", "BERR",
         "GSTART", "GSTEP", "GEND", "GERR", "READY")

_BST_INT = ("pwm", "pwm_r", "out", "start", "end", "flags", "seq", "res")
_FLOAT_KEYS = ("rem",)


def _is_int(v) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def _num(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def parse_seconds(v, max_sec: float = SEC_MAX) -> Optional[float]:
    """秒数を 0.1 秒単位に丸めて返す。数値でない・非有限・0.1未満・max_sec超は None(拒否)。
    例: 1.04 → 1.0、1.05 → 1.1 前後(浮動小数の丸め)、0.04 → None、30.04 → 30.0、30.06 → None。"""
    if not _num(v):
        return None
    tenths = int(math.floor(float(v) * 10 + 0.5 + 1e-9))
    if tenths < int(round(SEC_MIN * 10)):
        return None
    if tenths > int(round(min(float(max_sec), SEC_MAX) * 10)):
        return None
    return tenths / 10.0


def _motor(cmd, key="motor") -> Optional[str]:
    m = cmd.get(key)
    if not isinstance(m, str):
        return None
    m = m.strip().upper()
    return m if m in MOTORS else None


def validate_command(cmd, max_sec: float = SEC_MAX) -> Optional[str]:
    """OKなら None、拒否理由なら文字列。"""
    if not isinstance(cmd, dict):
        return "command is not an object"
    c = cmd.get("cmd")
    if not isinstance(c, str) or c not in CMDS:
        return f"unknown cmd: {c!r}"
    if c in SEQUENCE_CMDS or c == "poll":
        return None
    if c == "stop":
        if "motor" in cmd and cmd["motor"] is not None and _motor(cmd) is None:
            return "motor must be A or B"
        return None
    if _motor(cmd) is None:
        return "motor must be A or B"
    if c == "speed":
        p = cmd.get("pwm")
        if not (_is_int(p) and 0 <= p <= 255):
            return "pwm must be an integer 0..255"
        if cmd.get("dir") is not None:
            if _motor(cmd) != "A":
                return "dir is only for motor A (B has a single speed)"
            d = cmd.get("dir")
            if not isinstance(d, str) or d.strip().upper() not in SPEED_DIRS:
                return "dir must be F or R"
        return None
    # move
    d = cmd.get("dir")
    if not isinstance(d, str) or d.strip().upper() not in ("F", "R"):
        return "dir must be F or R"
    if parse_seconds(cmd.get("sec"), max_sec) is None:
        return f"sec must be a number {SEC_MIN}..{min(float(max_sec), SEC_MAX)}"
    if cmd.get("pwm") is not None:   # 任意: この1回の動きだけの PWM(設定された速度は変わらない)
        p = cmd.get("pwm")
        if not (_is_int(p) and 1 <= p <= 255):
            return "pwm must be an integer 1..255"
    return None


def normalize_command(cmd, max_sec: float = SEC_MAX) -> Optional[dict]:
    """検証して正規形(余計な項目なし・大文字・秒は丸め)にする。不正なら None。"""
    if validate_command(cmd, max_sec) is not None:
        return None
    c = cmd["cmd"]
    if c in SEQUENCE_CMDS or c == "poll":
        return {"cmd": c}
    if c == "stop":
        m = _motor(cmd) if cmd.get("motor") is not None else None
        return {"cmd": "stop", "motor": m} if m else {"cmd": "stop"}
    m = _motor(cmd)
    if c == "speed":
        n = {"cmd": "speed", "motor": m, "pwm": cmd["pwm"]}
        if cmd.get("dir") is not None:
            n["dir"] = cmd["dir"].strip().upper()
        return n
    out = {"cmd": "move", "motor": m, "dir": cmd["dir"].strip().upper(),
           "sec": parse_seconds(cmd["sec"], max_sec)}
    if cmd.get("pwm") is not None:
        out["pwm"] = cmd["pwm"]
    return out


def build_lines(cmd, max_sec: float = SEC_MAX) -> Optional[list]:
    """コマンドを主へ送る行(末尾改行つき)のリストにする。不正なら None。
    greet=GREET、bow=BOW、look=LOOK、stop=GS(全部)/ A S / B S、move=A FT 1.0 など(F→FT、R→RT。pwm つきは A FT 1.0 40=その1回だけの PWM)、speed=A SP 20(dir 付きは A SPF 20 / A SPR 20)、poll=AP と BP。"""
    n = normalize_command(cmd, max_sec)
    if n is None:
        return None
    c = n["cmd"]
    if c in SEQUENCE_CMDS:
        body = [c.upper()]
    elif c == "poll":
        body = ["AP", "BP"]
    elif c == "stop":
        body = [f"{n['motor']} S"] if "motor" in n else ["GS"]
    elif c == "speed":
        sp = {"F": "SPF", "R": "SPR"}.get(n.get("dir"), "SP")
        body = [f"{n['motor']} {sp} {n['pwm']}"]
    else:
        body = [f"{n['motor']} {'FT' if n['dir'] == 'F' else 'RT'} {n['sec']:.1f}" + (f" {n['pwm']}" if "pwm" in n else "")]
    return [b + NL for b in body]


def classify_line(line) -> str:
    """KINDS のどれか。不明な行は "UNKNOWN"(呼び出し側は無視する)。"""
    if not isinstance(line, str):
        return "UNKNOWN"
    s = line.strip()
    if not s:
        return "UNKNOWN"
    head = s.split(None, 1)[0]
    if head in KINDS:
        return head
    if s.startswith("i2c_master_bridge ready"):
        return "READY"
    return "UNKNOWN"


def line_rest(line: str) -> str:
    parts = line.strip().split(None, 1)
    return parts[1] if len(parts) > 1 else ""


def _kv(rest: str) -> Optional[dict]:
    out: dict = {}
    for tok in rest.split():
        if "=" not in tok:
            return None
        k, v = tok.split("=", 1)
        if not k or v == "":
            return None
        try:
            if k in _BST_INT or k == "pwm":
                out[k] = int(v)
            elif k in _FLOAT_KEYS:
                f = float(v)
                if not math.isfinite(f):
                    return None
                out[k] = f
            else:
                out[k] = v
        except ValueError:
            return None
    return out


def parse_line(line) -> Optional[dict]:
    """1行を解釈して {"kind": ...} の辞書にする。不明・壊れた行は None(無視)。
    AST/BST: state・pwm・rem ほか(BSTは out/start/end/flags/seq/res も)。
    GSTEP: n・target・cmd。GEND: result(done/abort/idle)。GERR/AERR/BERR/AEND/AWD: msg。"""
    kind = classify_line(line)
    if kind == "UNKNOWN":
        return None
    rest = line_rest(line)
    if kind in ("AST", "BST"):
        d = _kv(rest)
        if d is None or "state" not in d:
            return None
        d["kind"] = kind
        return d
    if kind == "GSTEP":
        toks = rest.split(None, 2)
        if len(toks) < 3 or not toks[0].isdigit() or toks[1] not in MOTORS:
            return None
        return {"kind": kind, "n": int(toks[0]), "target": toks[1], "cmd": toks[2].strip()}
    if kind == "GEND":
        r = rest.split(None, 1)[0] if rest else ""
        return {"kind": kind, "result": r} if r in ("done", "abort", "idle") else None
    if kind in ("GERR", "AERR", "BERR", "AEND", "AWD"):
        return {"kind": kind, "msg": rest}
    return {"kind": kind}
