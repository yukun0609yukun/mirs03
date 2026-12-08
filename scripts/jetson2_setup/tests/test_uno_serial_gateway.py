"""uno_serial_gateway のテスト。偽シリアル+ループバックのソケットだけ使う(実ポートは開かない)。"""
import socket
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import uno_serial_gateway as G  # noqa: E402


class FakeSerial:
    def __init__(self):
        self.written = b""
        self.rx = b""
        self.closed = False
        self.dead = False
        self.lock = threading.Lock()

    def feed(self, b):
        with self.lock:
            self.rx += b

    def read(self, n):
        if self.dead:
            raise OSError("unplugged")
        with self.lock:
            out, self.rx = self.rx[:n], self.rx[n:]
        if not out:
            time.sleep(0.01)
        return out

    def write(self, d):
        if self.dead:
            raise OSError("unplugged")
        self.written += d

    def close(self):
        self.closed = True


def wait_for(cond, t=3.0):
    end = time.time() + t
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


class GwBase(unittest.TestCase):
    allow = ()

    def setUp(self):
        self.sers, self.logs = [], []

        def opener(port, baud):
            s = FakeSerial()
            self.sers.append(s)
            return s
        self.gw = G.Gateway(port="fake", listen_port=0, allow=self.allow, serial_opener=opener,
                            logger=self.logs.append, backoff_min=0.05, backoff_max=0.1)
        self.gw.start()
        self.assertTrue(wait_for(lambda: self.gw._ser is not None))

    def tearDown(self):
        self.gw.stop()

    def connect(self):
        c = socket.create_connection(("127.0.0.1", self.gw.bound_port), timeout=2)
        return c


class RelayTest(GwBase):
    def test_bidirectional(self):
        c = self.connect()
        self.assertTrue(wait_for(lambda: self.gw._client is not None))
        c.sendall(b"AP\n")
        self.assertTrue(wait_for(lambda: self.sers[0].written == b"AP\n"))
        self.sers[0].feed(b"AST state=STOP\n")
        self.assertEqual(c.recv(100), b"AST state=STOP\n")
        c.close()

    def test_uno_output_dropped_without_client(self):
        self.sers[0].feed(b"junk\n")
        time.sleep(0.2)
        c = self.connect()
        self.assertTrue(wait_for(lambda: self.gw._client is not None))
        c.settimeout(0.3)
        with self.assertRaises(socket.timeout):
            c.recv(10)
        c.close()

    def test_second_client_rejected(self):
        c1 = self.connect()
        self.assertTrue(wait_for(lambda: self.gw._client is not None))
        c2 = self.connect()
        c2.settimeout(2)
        self.assertEqual(c2.recv(10), b"")
        self.assertTrue(any("すでに1台" in m for m in self.logs))
        c1.sendall(b"HB\n")   # 1台目は無事
        self.assertTrue(wait_for(lambda: self.sers[0].written == b"HB\n"))
        c1.close()
        c2.close()

    def test_disconnect_sends_stop(self):
        c = self.connect()
        self.assertTrue(wait_for(lambda: self.gw._client is not None))
        c.close()
        self.assertTrue(wait_for(lambda: self.sers[0].written == b"GS\nSTOP ALL\n"))
        self.assertTrue(wait_for(lambda: self.gw._client is None))
        c = self.connect()   # 再接続できる。Unoは開き直さない(リセットしない)
        self.assertTrue(wait_for(lambda: self.gw._client is not None))
        self.assertEqual(len(self.sers), 1)
        c.close()

    def test_uno_unplug_closes_client_and_reconnects(self):
        c = self.connect()
        self.assertTrue(wait_for(lambda: self.gw._client is not None))
        self.sers[0].dead = True
        c.settimeout(2)
        self.assertEqual(c.recv(10), b"")
        self.assertTrue(wait_for(lambda: len(self.sers) == 2 and self.gw._ser is self.sers[1]))
        c.close()


class DenyTest(unittest.TestCase):
    def test_disallowed_ip_dropped(self):
        gw = G.Gateway(port="fake", listen_port=0, allow=["10.9.9.9"], serial_opener=lambda p, b: FakeSerial(),
                       logger=lambda m: None)
        # 127.0.0.1 は許可リストに無い -> 即切断(0.0.0.0 でなく loopback 待受のまま allow だけ指定)
        logs = []
        gw.log = logs.append
        gw.start()
        try:
            self.assertTrue(wait_for(lambda: gw._ser is not None))
            c = socket.create_connection(("127.0.0.1", gw.bound_port), timeout=2)
            c.settimeout(2)
            self.assertEqual(c.recv(10), b"")
            self.assertTrue(any("許可されていない" in m for m in logs))
            c.close()
        finally:
            gw.stop()


class StartupTest(unittest.TestCase):
    def test_expose_requires_allow(self):
        with self.assertRaises(ValueError):
            G.Gateway(listen_addr="192.168.0.5")
        with self.assertRaises(SystemExit):
            G.main(["--listen-addr", "192.168.0.5"])
        with self.assertRaises(SystemExit):
            G.main(["--listen-addr", "192.168.0.5", "--allow", "notanip"])

    def test_loopback_needs_no_allow(self):
        G.Gateway(listen_addr="127.0.0.1")
        self.assertEqual(G.parse_allow(["1.2.3.4, 5.6.7.8", ""]), ["1.2.3.4", "5.6.7.8"])

    def test_find_uno(self):
        with tempfile.TemporaryDirectory() as d:
            pat = str(Path(d) / "usb-Arduino_*_3433030343635121C010-*")
            self.assertIsNone(G.find_uno(pat, lambda m: None))
            a = Path(d) / "usb-Arduino__www.arduino.cc__0043_3433030343635121C010-if00"
            a.write_text("")
            (Path(d) / "usb-Arduino__www.arduino.cc__0043_34330303436351103101-if00").write_text("")
            self.assertEqual(G.find_uno(pat, lambda m: None), str(a))
            (Path(d) / "usb-Arduino_Other_3433030343635121C010-if01").write_text("")
            self.assertIsNone(G.find_uno(pat, lambda m: None))


if __name__ == "__main__":
    unittest.main()
