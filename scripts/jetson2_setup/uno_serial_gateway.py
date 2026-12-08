#!/usr/bin/env python3
"""主Uno(腕+頭、シリアル番号 ...121C010)のUSBシリアルを、TCPで中継する小さなゲートウェイ(2台目のJetsonで動かす)。

1台目のROSノード(head_serial_node)は port=socket://<2台目のIP>:<ポート> でつなぐ。標準ライブラリ+pyserialだけ。
- 既定は 127.0.0.1 待受(外に公開しない)。有線LANのIPを --listen-addr に指定したときは --allow(許可するクライアントIP)が必須。認証は無い。
- クライアントは同時に1台だけ。許可外のIPは即切断。
- クライアントが切断したら、Unoへ GS と STOP ALL を送る(ROSノード停止・LAN断のときの安全側)。クライアントが居ない間のUno出力は捨てる。
- Unoは DTR を立てずに開く(接続・切断のたびにはリセットしない)。ただしLinuxでは open の瞬間に DTR が上がることがあり、
  その場合は、ゲートウェイ(とUnoのUSB再接続)の起動時に1回だけUnoがリセットされる。
- Uno側が抜けたら、クライアントを切って、バックオフしながら再接続を待つ。
"""
from __future__ import annotations

import argparse
import glob
import ipaddress
import os
import socket
import sys
import threading
import time

DEFAULT_PATTERN = "/dev/serial/by-id/usb-Arduino_*_3433030343635121C010-*"
DEFAULT_LISTEN_PORT = 5004
STOP_LINES = (b"GS\n", b"STOP ALL\n")


def log(msg: str):
    print(f"[uno_gateway {time.strftime('%H:%M:%S')}] {msg}", flush=True)


def find_uno(pattern: str = DEFAULT_PATTERN, logger=log):
    """by-id から一致するものを探す。ちょうど1つならそのパス、無し/複数なら None。"""
    hits = sorted(glob.glob(pattern))
    if len(hits) == 1:
        return hits[0]
    logger("Unoが見つかりません(待ちます)" if not hits else f"Unoの候補が複数あります({len(hits)}件)。待ちます")
    return None


def default_serial_opener(port: str, baud: int):
    """DTR/RTS を立てずに開く(可能な範囲で)。"""
    import serial  # type: ignore
    ser = serial.Serial()
    ser.port, ser.baudrate = port, baud
    ser.timeout, ser.write_timeout = 0.1, 1.0
    ser.dsrdtr = ser.rtscts = ser.xonxoff = False
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def is_loopback(addr: str) -> bool:
    if addr == "localhost":
        return True
    try:
        return ipaddress.ip_address(addr).is_loopback
    except ValueError:
        return False


def parse_allow(items) -> list:
    out = []
    for it in items or []:
        for tok in str(it).replace(",", " ").split():
            out.append(str(ipaddress.ip_address(tok)))   # 不正なら ValueError
    return out


class Gateway:
    def __init__(self, port=None, baud=115200, listen_addr="127.0.0.1", listen_port=DEFAULT_LISTEN_PORT,
                 allow=(), pattern=DEFAULT_PATTERN, serial_opener=default_serial_opener,
                 logger=log, backoff_max=10.0, backoff_min=1.0):
        if not is_loopback(listen_addr) and not allow:
            raise ValueError("外に公開するときは --allow が必須です")
        self.port, self.baud, self.pattern = port, baud, pattern
        self.listen_addr, self.listen_port = listen_addr, listen_port
        self.allow = set(allow or ())
        self.opener, self.log = serial_opener, logger
        self.backoff_min, self.backoff_max = backoff_min, backoff_max
        self._lock = threading.Lock()
        self._wlock = threading.Lock()
        self._ser = None
        self._client = None
        self._stop = threading.Event()
        self._srv = None
        self.bound_port = None
        self._threads = []

    # ---- 起動・停止 ----
    def start(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.listen_addr, self.listen_port))
        srv.listen(4)
        srv.settimeout(0.2)
        self._srv = srv
        self.bound_port = srv.getsockname()[1]
        self.log(f"待受開始 {self.listen_addr}:{self.bound_port}(許可IP: {sorted(self.allow) or '127.0.0.1のみ(ループバック)'})")
        for fn, name in ((self._uno_loop, "uno"), (self._accept_loop, "accept")):
            t = threading.Thread(target=fn, name=name, daemon=True)
            t.start()
            self._threads.append(t)

    def stop(self):
        self._stop.set()
        self._close_client()
        with self._lock:
            ser, self._ser = self._ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:  # noqa: BLE001
                pass
        if self._srv is not None:
            self._srv.close()
        for t in self._threads:
            t.join(2)

    # ---- Uno側 ----
    def _uno_loop(self):
        delay = self.backoff_min
        while not self._stop.is_set():
            path = self.port or find_uno(self.pattern, self.log)
            ser = None
            if path:
                try:
                    ser = self.opener(path, self.baud)
                except Exception as exc:  # noqa: BLE001
                    self.log(f"Unoを開けません({path}): {exc}")
            if ser is None:
                self._stop.wait(delay)
                delay = min(delay * 2, self.backoff_max)
                continue
            delay = self.backoff_min
            with self._lock:
                self._ser = ser
            self.log(f"Unoに接続しました({path})。接続・切断でのリセットはしません(open時のDTRだけは環境による)")
            self._read_uno(ser)
            with self._lock:
                self._ser = None
            try:
                ser.close()
            except Exception:  # noqa: BLE001
                pass
            if not self._stop.is_set():
                self.log("Unoとの接続が切れました。クライアントを切って再接続を待ちます")
                self._close_client()
                self._stop.wait(self.backoff_min)

    def _read_uno(self, ser):
        while not self._stop.is_set():
            try:
                data = ser.read(1024)
            except Exception as exc:  # noqa: BLE001
                self.log(f"Uno読み取り失敗: {exc}")
                return
            if not data:
                continue
            with self._lock:
                c = self._client
            if c is None:
                continue   # クライアントが居ない間の出力は捨てる
            try:
                c.sendall(data)
            except OSError:
                self._close_client()

    def _write_uno(self, data: bytes) -> bool:
        with self._lock:
            ser = self._ser
        if ser is None:
            return False
        with self._wlock:
            try:
                ser.write(data)
                return True
            except Exception as exc:  # noqa: BLE001
                self.log(f"Uno書き込み失敗: {exc}")
                return False

    def _close_client(self):
        with self._lock:
            c, self._client = self._client, None
        if c is not None:
            try:
                c.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                c.close()
            except OSError:
                pass

    # ---- TCP側 ----
    def _accept_loop(self):
        while not self._stop.is_set():
            try:
                conn, addr = self._srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            ip = addr[0]
            allowed = (ip in self.allow) if self.allow else ipaddress.ip_address(ip).is_loopback
            if not allowed:
                self.log(f"拒否: 許可されていないIP {ip}")
                conn.close()
                continue
            with self._lock:
                busy = self._client is not None
                no_uno = self._ser is None
                if not busy and not no_uno:
                    self._client = conn
            if busy:
                self.log(f"拒否: すでに1台つながっています(接続元 {ip})")
                conn.close()
                continue
            if no_uno:
                self.log(f"拒否: Unoが未接続です(接続元 {ip})")
                conn.close()
                continue
            self.log(f"クライアント接続: {ip}")
            t = threading.Thread(target=self._client_loop, args=(conn, ip), name="client", daemon=True)
            t.start()

    def _client_loop(self, conn, ip):
        conn.settimeout(0.5)
        while not self._stop.is_set():
            try:
                data = conn.recv(1024)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            if not self._write_uno(data):
                break
        with self._lock:
            mine = self._client is conn
        if mine:
            self._close_client()
        else:
            try:
                conn.close()
            except OSError:
                pass
        if self._stop.is_set():
            return
        self.log(f"クライアント切断: {ip}。Unoへ GS / STOP ALL を送ります")
        for ln in STOP_LINES:
            self._write_uno(ln)


def build_parser():
    env = os.environ.get
    p = argparse.ArgumentParser(description="主UnoのUSBシリアルをTCPで中継する(認証なし。有線LAN内だけで使う)")
    p.add_argument("--uno-port", default=env("UNO_SERIAL_PORT", ""), help="Unoのポート(by-idの固定名)。空なら by-id から ...121C010 を探す")
    p.add_argument("--pattern", default=env("UNO_SERIAL_PATTERN", DEFAULT_PATTERN))
    p.add_argument("--listen-addr", default=env("UNO_GATEWAY_LISTEN_ADDR", "127.0.0.1"))
    p.add_argument("--listen-port", type=int, default=int(env("UNO_GATEWAY_PORT", str(DEFAULT_LISTEN_PORT))))
    p.add_argument("--allow", action="append", default=[env("UNO_GATEWAY_ALLOW", "")], help="許可するクライアントIP(複数指定可、カンマ/空白区切りも可)")
    p.add_argument("--baud", type=int, default=115200)
    return p


def main(argv=None):
    p = build_parser()
    a = p.parse_args(argv)
    try:
        allow = parse_allow(a.allow)
    except ValueError as exc:
        p.error(f"--allow のIPが不正です: {exc}")
    if not is_loopback(a.listen_addr) and not allow:
        p.error("外に公開する(--listen-addr が127.0.0.1以外)ときは、--allow(許可するクライアントIP)が必須です")
    gw = Gateway(port=a.uno_port or None, baud=a.baud, listen_addr=a.listen_addr, listen_port=a.listen_port,
                 allow=allow, pattern=a.pattern)
    gw.start()
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        gw.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
