#!/usr/bin/env python3
"""TCPの中継(2026-12-04)。1台目の <待受ポート> に来た接続を、そのまま、別のホストの <転送先ポート> へつなぐ。

使いみち: iPad(1台目のWi-Fi nokosahen、10.42.0.x)は、有線LANの2台目(198.51.100.3)へ、IP転送(ip_forward、Dockerのiptables)に
頼らずに届かせたい。1台目で、このスクリプトを動かし、iPadは http://192.0.2.1:8200/ を開く(2台目の talk_server 8200 へ中継される)。

使い方:
    python3 tcp_forward.py --listen 0.0.0.0:8200 --to 198.51.100.3:8200 [--allow 192.0.2.0/24]
- 標準ライブラリだけ(asyncio)。中身は見ない・書き換えない(HTTPのまま、バイトを中継するだけ)。
- --allow: 接続を受けるクライアントのネットワーク(CIDR。複数指定可)。省略時は、1台目のWi-Fi(192.0.2.0/24)と、ループバックだけ。
- 同時接続の上限(--max-conns、既定 64)。転送先に届かないときは、接続を、すぐ閉じる(ログに残す)。
- 秘密は扱わない。認証はない(talk_server 側にも、認証がない。信頼できるネットワークの中だけで使う)。
"""
import argparse
import asyncio
import ipaddress
import sys
import time

BUF = 65536


def log(msg):
    print("[tcp_forward %s] %s" % (time.strftime("%H:%M:%S"), msg), flush=True)


def parse_hostport(s):
    host, _, port = s.rpartition(":")
    if not host or not port.isdigit():
        raise argparse.ArgumentTypeError("host:port の形で指定してください: %r" % s)
    p = int(port)
    if not (1 <= p <= 65535):
        raise argparse.ArgumentTypeError("ポートは 1〜65535: %r" % s)
    return host, p


async def pump(reader, writer):
    try:
        while True:
            data = await reader.read(BUF)
            if not data:
                break
            writer.write(data)
            await writer.drain()
    except (ConnectionError, asyncio.CancelledError, OSError):
        pass
    finally:
        try:
            writer.close()
        except Exception:
            pass


def make_handler(dst_host, dst_port, nets, sem):
    async def handle(cr, cw):
        peer = cw.get_extra_info("peername")
        ip = peer[0] if peer else ""
        try:
            addr = ipaddress.ip_address(ip)
        except ValueError:
            cw.close()
            return
        if not any(addr in n for n in nets):
            log("許可外のIPを拒否: %s" % ip)
            cw.close()
            return
        if sem.locked():
            log("同時接続の上限に達したため拒否: %s" % ip)
            cw.close()
            return
        async with sem:
            try:
                ur, uw = await asyncio.wait_for(asyncio.open_connection(dst_host, dst_port), timeout=5)
            except Exception as e:
                log("転送先 %s:%d に届きません(%s): クライアント %s" % (dst_host, dst_port, type(e).__name__, ip))
                cw.close()
                return
            await asyncio.gather(pump(cr, uw), pump(ur, cw))
    return handle


async def main(args):
    nets = [ipaddress.ip_network(n, strict=False) for n in (args.allow or ["192.0.2.0/24"])]
    nets.append(ipaddress.ip_network("127.0.0.0/8"))
    lh, lp = args.listen
    dh, dp = args.to
    sem = asyncio.Semaphore(args.max_conns)
    server = await asyncio.start_server(make_handler(dh, dp, nets, sem), lh, lp)
    log("待受 %s:%d → 転送先 %s:%d(許可: %s)" % (lh, lp, dh, dp, ", ".join(str(n) for n in nets)))
    async with server:
        await server.serve_forever()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="TCPの中継")
    ap.add_argument("--listen", type=parse_hostport, required=True, help="待受 host:port(例 0.0.0.0:8200)")
    ap.add_argument("--to", type=parse_hostport, required=True, help="転送先 host:port(例 198.51.100.3:8200)")
    ap.add_argument("--allow", action="append", help="接続を受けるクライアントのネットワーク(CIDR)。複数指定可")
    ap.add_argument("--max-conns", type=int, default=64)
    a = ap.parse_args()
    try:
        asyncio.run(main(a))
    except KeyboardInterrupt:
        log("停止")
        sys.exit(0)
