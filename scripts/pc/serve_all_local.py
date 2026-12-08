"""PCだけで、新しい管理画面・サイトを全部起動する(ROS・Jetson・ロボット・Arduino・シリアルは使わない)。

本物のコード(nokosahen_core の dashboard_common / display_hub / exhibit_demo / talk_proxy など、ipad_talk/talk_server.py)をそのまま使う。
偽にするのは、ロボット・ハードとの接続先だけ(腕・頭のコントローラーは publish を記録するだけ、voice_bridge と Ollama は固定応答の偽サーバー、
展示デモの画像はここで作る見本画像)。ロボットには何も送らない。

使い方:
    python scripts/pc/serve_all_local.py [--port 8090] [--mobile-port 8095] [--talk-port 8200] [--bridge-port 8100] [--ollama-port 8101]
                                         [--password パスワード] [--no-auth] [--bind 0.0.0.0]

起動するもの:
    8090  管理画面 PC版(ログイン画面あり。/display=iPad表示、/demo=展示デモ(既定OFF。管理画面からON))
    8095  管理画面 スマホ版
    8200  iPad対話 talk_server(サブプロセス。/start /mood /)
    8100  偽の voice_bridge   8101  偽の Ollama   (どちらも固定のJSONを返すだけ。音は鳴らない)

アカウント(起動のたびに作る仮のもの。本物のアカウントは使わない・読まない):
    管理者 TL / operator kari-op(腕・頭・展示デモを操作できる) / guest(パスワード無し・閲覧のみ)
    /display のログイン ADMIN_ACCOUNT も同じ一時パスワード。
    パスワード: --password、または環境変数 SERVE_ALL_PASSWORD。無ければ起動のたびにランダム(起動時に1回だけ表示)。
    --no-auth : 認証なし(開発用)。ログイン画面は出ない。
iPad表示の確認(2026-12-01):
    - 「iPad対話」モード: 管理画面 設定タブ →「アンケート(頭部ディスプレイ)」→「iPad対話を表示」。/display が、http://127.0.0.1:<talk-port>/start を
      iframe で画面いっぱいに出す(talk_public_url をこのURLにしたのと同じ)。「お客さん向けに戻す」で自動で戻る。
    - 複数端末: /display を、ブラウザの別の窓(普通の窓とシークレット窓、または別のブラウザ)で開く(端末IDはブラウザの localStorage に持つので、
      同じブラウザの別タブは同じ端末)。ログインすると、来た順に1台目・2台目になる。管理画面の「表示端末」カードで、端末ごとに表示と名前を指定する。
      端末の名簿は一時フォルダ(display_devices.json)に書く。
Ctrl+C で全部止まる(サブプロセスも)。
"""
import argparse
import atexit
import json
import os
import secrets
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import types
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PKG = ROOT / "ros2_ws/src/nokosahen_core"
sys.path.insert(0, str(PKG))


def _install_stubs():
    """ROSが無い環境用のスタブ(あれば本物を使う)。serve_display_local.py と同じ流儀。"""
    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m

    class Msg:
        def __init__(self, *a, **k):
            self.data = None

    class _Any:
        def __init__(self, *a, **k):
            self.data = None

    class _AutoMod(types.ModuleType):
        def __getattr__(self, item):
            if item.startswith("__"):
                raise AttributeError(item)
            return _Any

    try:
        import geometry_msgs.msg  # noqa: F401
        import nav_msgs.msg  # noqa: F401
        import std_msgs.msg  # noqa: F401
    except Exception:  # noqa: BLE001
        mod("geometry_msgs")
        mod("geometry_msgs.msg", PoseStamped=Msg, Twist=Msg)
        mod("nav_msgs")
        mod("nav_msgs.msg", Odometry=Msg)
        mod("std_msgs")
        mod("std_msgs.msg", Bool=Msg, Float32MultiArray=Msg, String=Msg, Empty=Msg)
    try:
        import rclpy.node  # noqa: F401
        import rclpy.qos  # noqa: F401
    except Exception:  # noqa: BLE001
        for n in ("rclpy", "rclpy.node", "rclpy.qos"):
            sys.modules[n] = _AutoMod(n)


def parse_args(argv):
    p = argparse.ArgumentParser(description="PCだけで管理画面・サイトを全部起動する(ロボットには何も送らない)")
    p.add_argument("--port", type=int, default=8090, help="管理画面 PC版(既定 8090)")
    p.add_argument("--mobile-port", type=int, default=8095, help="管理画面 スマホ版(既定 8095)")
    p.add_argument("--talk-port", type=int, default=8200, help="iPad対話 talk_server(既定 8200)")
    p.add_argument("--bridge-port", type=int, default=8100, help="偽の voice_bridge(既定 8100)")
    p.add_argument("--ollama-port", type=int, default=8101, help="偽の Ollama(既定 8101)")
    p.add_argument("--password", default="", help="仮アカウント共通のパスワード(省略=ランダム。環境変数 SERVE_ALL_PASSWORD でも可)")
    p.add_argument("--no-auth", action="store_true", help="認証なし(開発用。ログイン画面を出さない)")
    p.add_argument("--bind", default="0.0.0.0", help="待ち受けアドレス(既定 0.0.0.0。PCだけなら 127.0.0.1)")
    return p.parse_args(argv)


# ---------------------------------------------------------------- 偽物(ロボット・ハード・2台目側)
class FakeTeleop:
    """操作部品の代わり。ロボットには何も出さない。"""
    soft_estop_engaged = False

    def __init__(self):
        self.cmd_vel_pub = types.SimpleNamespace(publish=lambda m: None)

    def handle_drive(self, *a, **k):
        return True

    def handle_soft_estop(self, engaged):
        self.soft_estop_engaged = bool(engaged)

    def status(self):
        return {}

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        return lambda *a, **k: {}


class FakeNode:
    """ArmController / HeadController が使う ROS ノードの代わり。publish を記録するだけ(どこにも送らない)。"""
    def __init__(self):
        self.published = []

    def create_publisher(self, typ, topic, qos):
        node = self

        class Pub:
            def publish(self, msg):
                node.published.append((topic, msg.data))
                del node.published[:-200]
        return Pub()

    def create_subscription(self, *a, **k):
        return None

    def create_timer(self, *a, **k):
        return None


def _send_json(h, code, obj):
    body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
    h.send_response(code)
    h.send_header("Content-Type", "application/json; charset=utf-8")
    h.send_header("Content-Length", str(len(body)))
    h.end_headers()
    h.wfile.write(body)


class FakeBridge(BaseHTTPRequestHandler):
    """偽の voice_bridge。talk_server が呼ぶ /status /announce_state と、POST(/speak /announce* /stop_playback)に固定のJSONを返す。音は出ない。"""
    def log_message(self, *a):
        pass

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path == "/status":
            _send_json(self, 200, {"ok": True, "speaking": False, "queue_length": 0, "fake": True})
        elif path == "/announce_state":
            _send_json(self, 200, {})
        else:
            _send_json(self, 404, {"ok": False})

    def do_POST(self):
        n = int(self.headers.get("Content-Length", "0") or 0)
        self.rfile.read(n)
        _send_json(self, 200, {"ok": True, "dropped": 0, "queued": 0, "fake": True})


class FakeOllama(BaseHTTPRequestHandler):
    """偽の Ollama。/api/tags と /api/generate(固定の返事)。"""
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path.split("?", 1)[0] == "/api/tags":
            _send_json(self, 200, {"models": []})
        else:
            _send_json(self, 404, {})

    def do_POST(self):
        n = int(self.headers.get("Content-Length", "0") or 0)
        self.rfile.read(n)
        _send_json(self, 200, {"response": "これは偽のOllamaの返事です。", "done": True})


def _serve(handler, bind, port):
    srv = ThreadingHTTPServer((bind, port), handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def make_sample_png(path, w=640, h=360):
    """標準ライブラリだけで見本のPNG(縞と枠)を作る。ロボットのOCR画像の代わり。"""
    rows = []
    for y in range(h):
        row = bytearray([0])
        for x in range(w):
            if 20 <= x < w - 20 and 20 <= y < h - 20 and (x < 24 or x >= w - 24 or y < 24 or y >= h - 24):
                row += b"\xff\x80\x00"
            else:
                row += bytes((40 + x * 160 // w, 60 + y * 120 // h, 140 + (x // 40 % 2) * 60))
        rows.append(bytes(row))

    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    png = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(b"".join(rows))) + chunk(b"IEND", b""))
    Path(path).write_bytes(png)


# ---------------------------------------------------------------- 展示デモ「加工の途中経過」の見本(PCのローカル確認専用)
# 【注意】これは見本です。実機のOCR(tablet_ocr_reader.py)の出力ではありません。実機では OCR 側の /api/stages.json が、本物の前処理
# (crop_roi -> グレー化 -> 拡大 -> 大津の二値化 -> 1文字ずつの切り分け)と同じ順の画像を返します。ここでは、ROSも、カメラも、OpenCVも
# 使わず、標準ライブラリだけの簡易版(グレー化・拡大・大津の二値化・列ごとの切り分け)で、7セグ風の数字を描いた見本の画面から、
# 同じ6段階の画像(PNG)を作ります。段階の名前(key)と順番は、実機と同じです。
_SEG = {0: "abcdef", 1: "bc", 2: "abdeg", 3: "abcdg", 4: "bcfg", 5: "acdfg", 6: "acdefg", 7: "abc", 8: "abcdefg", 9: "abcdfg"}


def _png(w, h, rows, color_type):
    """rows: 行ごとの bytes(グレー=1バイト/画素、RGB=3バイト/画素)。標準ライブラリだけでPNGにする。"""
    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    raw = b"".join(b"\x00" + bytes(r) for r in rows)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, color_type, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))


def make_sample_stages(value=23, w=640, h=360):
    """見本の6段階 [(key, w, h, PNG bytes)] を作る(純Python。起動時に1回だけ)。"""
    roi = (360, 110, 580, 250)                       # 切り出し枠(x1, y1, x2, y2)
    seed = [12345]

    def noise(n):
        seed[0] = (seed[0] * 1103515245 + 12345) & 0x7FFFFFFF
        return (seed[0] >> 16) % (2 * n + 1) - n
    # 1. 見本のタブレット画面(明るさのムラ・ノイズつき)。白っぽい画面に、暗い7セグ風の数字
    lit = [[False] * w for _ in range(h)]
    dw, dh, t, gap = 62, 110, 12, 24
    x0, y0 = roi[0] + 26, roi[1] + 15
    for i, ch_ in enumerate(f"{value:02d}"):
        x = x0 + i * (dw + gap)
        rects = {"a": (x, y0, x + dw, y0 + t), "d": (x, y0 + dh - t, x + dw, y0 + dh),
                 "g": (x, y0 + dh // 2 - t // 2, x + dw, y0 + dh // 2 + t // 2),
                 "f": (x, y0, x + t, y0 + dh // 2), "b": (x + dw - t, y0, x + dw, y0 + dh // 2),
                 "e": (x, y0 + dh // 2, x + t, y0 + dh), "c": (x + dw - t, y0 + dh // 2, x + dw, y0 + dh)}
        for seg in _SEG[int(ch_)]:
            ax, ay, bx, by = rects[seg]
            for yy in range(ay, by):
                for xx in range(ax, bx):
                    lit[yy][xx] = True
    rgb = []
    for y in range(h):
        row = bytearray()
        for x in range(w):
            if x < 40 or x >= w - 40 or y < 30 or y >= h - 30:
                base = (45, 50, 62)                      # タブレットの縁
            else:
                shade = 215 - (x + y) // 12              # 左上が明るく右下が暗い照明のムラ
                base = (38, 44, 52) if lit[y][x] else (shade, shade + 4, shade - 2)
            row += bytes(max(0, min(255, c + noise(7))) for c in base)
        rgb.append(row)
    # 2. 切り出し枠(緑)
    frame = [bytearray(r) for r in rgb]
    x1, y1, x2, y2 = roi
    green = b"\x00\xc8\x00"
    for t_ in range(3):
        for x in range(x1 - t_, x2 + t_):
            for y in (y1 - t_, y2 + t_ - 1):
                frame[y][x * 3:x * 3 + 3] = green
        for y in range(y1 - t_, y2 + t_):
            for x in (x1 - t_, x2 + t_ - 1):
                frame[y][x * 3:x * 3 + 3] = green
    crop = [bytes(rgb[y][x1 * 3:x2 * 3]) for y in range(y1, y2)]
    cw, ch = x2 - x1, y2 - y1
    # 3. グレー化(輝度)
    gray = [bytes((299 * r[i] + 587 * r[i + 1] + 114 * r[i + 2]) // 1000 for i in range(0, len(r), 3)) for r in crop]
    # 4. 拡大(2倍。見本は最近傍。実機は設定の倍率と、必要なら画質補正)
    big = []
    for r in gray:
        d = bytes(v for p in r for v in (p, p))
        big += [d, d]
    bw, bh = cw * 2, ch * 2
    # 5. 大津の二値化(純Python)
    hist = [0] * 256
    for r in big:
        for v in r:
            hist[v] += 1
    total, sum_all = bw * bh, sum(i * c for i, c in enumerate(hist))
    best, thr, wb, sb = -1.0, 127, 0, 0
    for i in range(256):
        wb += hist[i]
        if wb == 0 or wb == total:
            continue
        sb += i * hist[i]
        mb, mf = sb / wb, (sum_all - sb) / (total - wb)
        var = wb * (total - wb) * (mb - mf) ** 2
        if var > best:
            best, thr = var, i
    binary = [bytes(255 if v > thr else 0 for v in r) for r in big]
    # 6. 1文字ずつの切り分け(暗い画素の列の連なりを数字とみなして、枠を描く。実機は輪郭検出)
    cols = [any(binary[y][x] == 0 for y in range(bh)) for x in range(bw)]
    runs, start = [], None
    for x in range(bw + 1):
        on = x < bw and cols[x]
        if on and start is None:
            start = x
        elif not on and start is not None:
            runs.append((start, x - 1))
            start = None
    marked = [bytearray(v for p in r for v in (p, p, p)) for r in binary]
    box = b"\x00\xa0\x00"
    for a, b in runs:
        ys = [y for y in range(bh) if any(binary[y][x] == 0 for x in range(a, b + 1))]
        top, bot = max(0, min(ys) - 6), min(bh - 1, max(ys) + 6)      # 少し外側に、太さ3の枠
        left, right = max(0, a - 6), min(bw - 1, b + 6)
        for k in range(3):
            for x in range(left + k, right - k + 1):
                for y in (top + k, bot - k):
                    marked[y][x * 3:x * 3 + 3] = box
            for y in range(top + k, bot - k + 1):
                for x in (left + k, right - k):
                    marked[y][x * 3:x * 3 + 3] = box
    return [("frame", w, h, _png(w, h, frame, 2)), ("crop", cw, ch, _png(cw, ch, crop, 2)), ("gray", cw, ch, _png(cw, ch, gray, 0)),
            ("enlarge", bw, bh, _png(bw, bh, big, 0)), ("binary", bw, bh, _png(bw, bh, binary, 0)), ("digits", bw, bh, _png(bw, bh, marked, 2))]


class SampleStages:
    """ExhibitDemo の stage_source(OcrAdminProxy.get_stages と同じ形を返す見本。実機のOCRの出力ではない)。"""
    configured = True

    def __init__(self, value=23):
        self.value = value
        self._stages = [{"key": k, "w": w, "h": h, "data": data} for k, w, h, data in make_sample_stages(value)]

    def get_stages(self):
        return 200, {"slot": "A", "label": "Aランチ", "value": self.value, "stages": self._stages}


def lan_ips():
    ips = []
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except OSError:
        pass
    return ips


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    _install_stubs()
    try:
        import yaml  # noqa: F401  (仮のoperatorアカウントの定義に必要。python -I だとユーザー領域のPyYAMLが見えないので -I は付けない)
    except ImportError:
        sys.exit("PyYAML が必要です(pip install pyyaml)。python -I では、ユーザー領域のパッケージが見えないので、-I を付けずに起動してください。")
    from nokosahen_core import accounts as acc
    from nokosahen_core import dashboard_common as dc
    from nokosahen_core import display_hub as dh
    from nokosahen_core import ephemeral_overrides as eo
    from nokosahen_core import full_dashboard_node as fd
    from nokosahen_core.display_survey import SurveyStore
    from nokosahen_core.exhibit_demo import ExhibitDemo
    from nokosahen_core.motion_actions import MotionActionsStore
    from nokosahen_core.talk_proxy import TalkProxy, talk_display_url

    password = args.password or os.environ.get("SERVE_ALL_PASSWORD", "")
    random_pw = not password
    if random_pw:
        password = secrets.token_urlsafe(9)      # 起動のたびに新しい一時パスワード
    tmp = Path(tempfile.mkdtemp(prefix="nk_all_local_"))
    procs, servers = [], []

    def cleanup():
        for s in servers:
            try:
                s.shutdown()
                s.server_close()
            except Exception:  # noqa: BLE001
                pass
        for p in procs:
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    p.kill()
        servers.clear()
        procs.clear()
    atexit.register(cleanup)

    # 偽の bridge / Ollama
    servers.append(_serve(FakeBridge, "127.0.0.1", args.bridge_port))
    servers.append(_serve(FakeOllama, "127.0.0.1", args.ollama_port))

    # talk_server(サブプロセス)。本物のコード。宛先は偽の bridge / Ollama
    env = dict(os.environ, TALK_PORT=str(args.talk_port), TALK_BIND=args.bind,
               TALK_BRIDGE_URL=f"http://127.0.0.1:{args.bridge_port}",
               OLLAMA_URL=f"http://127.0.0.1:{args.ollama_port}/api/generate", PYTHONUNBUFFERED="1")
    talk_log = open(tmp / "talk_server.log", "wb")
    procs.append(subprocess.Popen([sys.executable, "-u", str(ROOT / "ipad_talk/talk_server.py")], env=env, cwd=str(ROOT / "ipad_talk"),
                                  stdout=talk_log, stderr=subprocess.STDOUT))

    # 仮アカウント(一時フォルダ。本物の ~/.nokosahen_* は読まない・書かない)
    op_user = "kari-op"
    admin_user = "" if args.no_auth else "TL"
    admin_pw = "" if args.no_auth else password
    (tmp / "accounts.yaml").write_text(
        f'accounts:\n  - username: "{op_user}"\n    role: operator\n    password_hash: "{acc.hash_password(password, n=2 ** 14)}"\n'
        f'    enabled: true\n\noperator_permissions: {json.dumps(["arm.control", "head.control", "demo.control"])}\n', encoding="utf-8")
    store = acc.AccountStore(accounts_path=str(tmp / "accounts.yaml"), permissions_path=str(tmp / "operator_permissions.json"))
    eph = eo.EphemeralOverrides(None)

    # 展示デモ: 見本の画像(OCRの代わり)を一時フォルダに置く。既定OFF
    img_dir = tmp / "demo_images"
    img_dir.mkdir()
    make_sample_png(img_dir / "sample.png")
    demo = ExhibitDemo(None, str(img_dir), stage_source=SampleStages())   # 「加工の途中経過」は見本(実機のOCRの出力ではない)

    # iPad表示(DisplayHub)。見本の残数
    menu = {"state": {"items": [
        {"name": "日替わり定食", "initial": 60, "remaining": 24, "sold": 36},
        {"name": "カレーライス", "initial": 60, "remaining": 3, "sold": 57},
        {"name": "うどん", "initial": 41, "remaining": 0, "sold": 41}], "promote_item": "日替わり定食"}}
    talk_url = f"http://127.0.0.1:{args.talk_port}"
    talk_proxy = TalkProxy(talk_url, talk_url)     # iPad対話のURL(talk_public_url)。「iPad対話」モードは、この /start を iframe で出す
    hub = dh.DisplayHub(
        mode_file=str(tmp / "display_mode"), survey_store=SurveyStore(str(tmp / "survey")),
        devices_file=str(tmp / "display_devices.json"), talk_url_provider=lambda: talk_display_url(talk_proxy),   # 一時フォルダ(本物の ~/.nokosahen_* は触らない)
        customer_provider=lambda: dh.build_customer_payload(menu["state"], {"mode": "POLICY_NO_SCAN"}, 0.0, None, None),
        menu_state_provider=lambda: menu["state"], inventory_sink=lambda topic, payload: True)
    stop_tick = threading.Event()

    def tick():
        while not stop_tick.wait(1.0):
            try:
                hub.tick()
            except Exception:  # noqa: BLE001
                pass
    threading.Thread(target=tick, daemon=True).start()

    teleop = FakeTeleop()
    node = FakeNode()
    handler = dc.make_dashboard_handler(
        lambda: fd.HTML.encode("utf-8"), lambda: {"menu_state": menu["state"]}, teleop,
        survey_admin=dh.LocalDisplayAdmin(hub), display_hub=hub,
        display_auth_username="ADMIN_ACCOUNT", display_auth_password=password,
        exhibit_demo=demo, talk=talk_proxy,
        head=dc.HeadController(node), arm=dc.ArmController(node),
        motion_actions=MotionActionsStore(str(tmp / "motion_actions.json")),
        auth_username=admin_user, auth_password=admin_pw, enforce_single_controller=False,
        account_store=store, ephemeral=eph)
    mobile = dc.make_mobile_handler(
        lambda: fd.MOBILE_HTML.replace("__NK_FIELD_JS__", fd.NK_FIELD_JS).encode("utf-8"), lambda: {"menu_state": menu["state"]}, teleop,
        auth_username=admin_user, auth_password=admin_pw, enforce_single_controller=False,
        account_store=store, ephemeral=eph)
    try:
        servers.append(_serve(handler, args.bind, args.port))
        servers.append(_serve(mobile, args.bind, args.mobile_port))
    except OSError as exc:
        cleanup()
        sys.exit(f"ポートを使えません: {exc}\n(別のプロセスや Windows のポート転送(netsh portproxy)が使っている可能性。--port / --mobile-port で別のポートを指定してください)")

    hosts = [f"localhost"] + lan_ips()
    print("起動しました。ROS・ロボット・Arduino は使いません(ロボットには何も送りません)。止めるには Ctrl+C。")
    for label, port, path in (("管理画面 PC版 ", args.port, "/"), ("管理画面 スマホ版", args.mobile_port, "/"),
                              ("iPad表示(別端末はシークレット窓)", args.port, "/display"), ("展示デモ(管理画面でON後)", args.port, "/demo"),
                              ("iPad対話 開始", args.talk_port, "/start"), ("iPad対話 気分", args.talk_port, "/mood")):
        print(f"  {label:<18}: " + "   ".join(f"http://{h}:{port}{path}" for h in hosts if port != args.talk_port or h == "localhost"))
    print(f"  偽の voice_bridge: 127.0.0.1:{args.bridge_port} / 偽の Ollama: 127.0.0.1:{args.ollama_port}(固定応答。音は鳴らない)")
    if args.no_auth:
        print("  認証なし(--no-auth。/display だけ ADMIN_ACCOUNT でログイン)")
    print(f"  アカウント: 管理者 {admin_user or '(認証なし)'} / operator {op_user} / guest(パスワード無し・閲覧のみ) / /display は ADMIN_ACCOUNT")
    if random_pw:
        print(f"  パスワード(TL・{op_user}・ADMIN_ACCOUNT 共通): {password}   ← 一時パスワード(今回の起動だけ有効。この1回しか表示しません)")
    else:
        print("  パスワード: 指定されたもの(--password または SERVE_ALL_PASSWORD。表示しません)")
    print(f"  一時フォルダ: {tmp}(talk_server のログ: talk_server.log)")
    try:
        while True:
            time.sleep(1.0)
            if procs and procs[0].poll() is not None:
                print("talk_server が止まりました(ログを確認してください)。")
                break
    except KeyboardInterrupt:
        pass
    finally:
        stop_tick.set()
        cleanup()
        print("全部止めました。")


if __name__ == "__main__":
    main()
