"""頭・腕(head_serial_node)を起動できるようにする変更(2026-12-04)のテスト。
- start_all.sh --head: 付けたときだけ launch 引数に use_head_node / head_serial_port が入る(ドライラン)。by-idの探索(ダミーのディレクトリ)、無い/複数で中止、明示ポート
- 監視ループ: NOKOSAHEN_HEAD_PORT / ~/.nokosahen_head_port があるときだけ launch に引数を足す(偽のros2で受け取った引数を見る)。無ければ従来どおり
- persistent_base.launch.py が引数と head_serial_node を持ち、arm_serial_node は起動しない
Linux(WSL)のbashが無ければskip(静的検査は常に実行)。
"""
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
SCRIPTS = REPO / "scripts"
SERIAL = "3433030343635121C010"
BASH = shutil.which("bash") if not sys.platform.startswith("win") else None
HAVE = BASH is not None and shutil.which("flock") is not None


class StaticTest(unittest.TestCase):
    def test_launch_has_head_args_and_node(self):
        t = (REPO / "ros2_ws/src/nokosahen_bringup/launch/persistent_base.launch.py").read_text(encoding="utf-8")
        self.assertIn('DeclareLaunchArgument("use_head_node", default_value="false")', t)
        self.assertIn('DeclareLaunchArgument("head_serial_port", default_value="")', t)
        self.assertIn('executable="head_serial_node"', t)
        self.assertIn("IfCondition(use_head_node)", t)
        self.assertNotIn('executable="arm_serial_node"', t)  # 頭ノードが腕も扱う。ポートの取り合いを避ける

    def test_head_scripts_are_lf(self):
        for rel in ("head_port_resolve.sh", "start_all.sh", "run_persistent_base_supervised.sh", "pc/deploy_jetson1.sh"):
            self.assertNotIn(b"\r", (SCRIPTS / rel).read_bytes(), rel)


@unittest.skipUnless(HAVE, "Linuxのbashが無い")
class StartAllHeadTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.d = Path(self.tmp.name)
        self.byid = self.d / "by-id"
        self.byid.mkdir()

    def link(self, name):
        (self.byid / name).write_text("", encoding="utf-8")

    def go(self, args):
        env = dict(os.environ, NOKOSAHEN_SERIAL_BY_ID_DIR=str(self.byid), REPO=str(REPO), HOME=str(self.d))
        return subprocess.run([BASH, str(SCRIPTS / "start_all.sh"), "manual"] + args, env=env, capture_output=True,
                              text=True, encoding="utf-8", timeout=60, stdin=subprocess.DEVNULL)

    def test_default_has_no_head(self):
        r = self.go(["--dry-run"])
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertNotIn("use_head_node", r.stdout)

    def test_head_auto_finds_main_uno(self):
        self.link(f"usb-Arduino__www.arduino.cc__0043_{SERIAL}-if00")
        self.link("usb-Arduino__www.arduino.cc__0043_3433030343635111103101-if00")  # 従のUnoは対象外
        r = self.go(["--dry-run", "--head"])
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn(f"use_head_node:=true head_serial_port:={self.byid}/usb-Arduino__www.arduino.cc__0043_{SERIAL}-if00",
                      r.stdout)

    def test_head_explicit_ports(self):
        r = self.go(["--dry-run", "--head", "socket://198.51.100.3:5004", "--no-voice"])
        self.assertIn("use_head_node:=true head_serial_port:=socket://198.51.100.3:5004", r.stdout)
        r = self.go(["--dry-run", "--head", "/dev/serial/by-id/usb-X-if00"])
        self.assertIn("head_serial_port:=/dev/serial/by-id/usb-X-if00", r.stdout)

    def test_head_followed_by_option_is_auto(self):
        self.link(f"usb-Arduino_x_{SERIAL}-if00")
        r = self.go(["--dry-run", "--head", "--no-voice"])
        self.assertIn(f"head_serial_port:={self.byid}/usb-Arduino_x_{SERIAL}-if00", r.stdout)

    def test_head_none_or_many_aborts(self):
        r = self.go(["--head"])  # 無い(ドライランではない): 何も実行せず中止
        self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
        self.assertIn("見つかりません", r.stdout + r.stderr)
        self.assertNotIn("1) 時計合わせ", r.stdout)
        self.link(f"usb-Arduino_a_{SERIAL}-if00")
        self.link(f"usb-Arduino_b_{SERIAL}-if00")
        r = self.go(["--head"])
        self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
        self.assertIn("2 件", r.stdout + r.stderr)
        self.assertNotIn("1) 時計合わせ", r.stdout)

    def test_head_dry_run_with_none_warns_only(self):
        r = self.go(["--dry-run", "--head"])
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("警告", r.stdout)


@unittest.skipUnless(HAVE, "Linuxのbash/flockが無い")
class SupervisorHeadTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        d = self.d = Path(self.tmp.name)
        (d / "bin").mkdir()
        fake = d / "bin" / "ros2"
        fake.write_text(f'#!/bin/sh\necho "$@" >> "{d}/ros2_args"\nexec sleep 300\n', encoding="utf-8")
        fake.chmod(0o755)
        sc = d / "mirs2603_nokosahen" / "scripts"
        sc.mkdir(parents=True)
        for n in ("dds_wired_env.sh", "run_persistent_base_supervised.sh", "head_port_resolve.sh"):
            (sc / n).write_bytes((SCRIPTS / n).read_bytes().replace(b"\r\n", b"\n"))
        (d / "mirs2603_nokosahen" / "config").mkdir()
        for src in (REPO / "config").glob("*"):
            if src.is_file():
                (d / "mirs2603_nokosahen" / "config" / src.name).write_bytes(src.read_bytes().replace(b"\r\n", b"\n"))
        for rel in ("lidar_src_build/install", "microros_ws/install"):
            (d / rel).mkdir(parents=True)
            (d / rel / "setup.bash").write_text(f'export PATH="{d / "bin"}:$PATH"\n', encoding="utf-8")
        self.byid = d / "by-id"
        self.byid.mkdir()
        self.env = dict(os.environ, HOME=str(d), PATH=str(d / "bin") + os.pathsep + os.environ["PATH"],
                        NOKOSAHEN_SUPERVISOR_LOCK=str(d / "sup.lock"), NOKOSAHEN_DDS_WIRED="0",
                        NOKOSAHEN_SERIAL_BY_ID_DIR=str(self.byid))
        for k in ("NOKOSAHEN_HEAD_PORT", "EXTRA_LAUNCH_ARGS", "NOKOSAHEN_ALLOW_MULTI_BASE"):
            self.env.pop(k, None)

    def launch_args(self, **extra):
        env = dict(self.env, **extra)
        p = subprocess.Popen([BASH, str(self.d / "mirs2603_nokosahen/scripts/run_persistent_base_supervised.sh"), "rc_only"],
                             env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        try:
            f = self.d / "ros2_args"
            end = time.time() + 20
            while time.time() < end and not (f.exists() and f.read_text().strip()):
                time.sleep(0.1)
            return f.read_text().strip() if f.exists() else ""
        finally:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except Exception:  # noqa: BLE001
                pass
            p.wait(timeout=5)
            (self.d / "ros2_args").unlink(missing_ok=True)

    def test_default_has_no_head(self):
        a = self.launch_args()
        self.assertIn("persistent_base.launch.py", a)
        self.assertNotIn("use_head_node", a)

    def test_env_port_adds_head(self):
        a = self.launch_args(NOKOSAHEN_HEAD_PORT="socket://198.51.100.3:5004")
        self.assertIn("use_head_node:=true head_serial_port:=socket://198.51.100.3:5004", a)

    def test_file_port_adds_head(self):
        (self.d / ".nokosahen_head_port").write_text("/dev/serial/by-id/usb-X-if00\r\n", encoding="utf-8")
        a = self.launch_args()
        self.assertIn("use_head_node:=true head_serial_port:=/dev/serial/by-id/usb-X-if00", a)
        self.assertNotIn("\r", a)

    def test_auto_resolves_and_missing_falls_back(self):
        a = self.launch_args(NOKOSAHEN_HEAD_PORT="auto")  # 見つからない: 頭なしで起動(落ちない)
        self.assertIn("persistent_base.launch.py", a)
        self.assertNotIn("use_head_node", a)
        (self.byid / f"usb-Arduino_x_{SERIAL}-if00").write_text("", encoding="utf-8")
        a = self.launch_args(NOKOSAHEN_HEAD_PORT="auto")
        self.assertIn(f"head_serial_port:={self.byid}/usb-Arduino_x_{SERIAL}-if00", a)

    def test_existing_extra_args_win(self):
        a = self.launch_args(NOKOSAHEN_HEAD_PORT="/dev/x", EXTRA_LAUNCH_ARGS="use_head_node:=true head_serial_port:=/dev/y")
        self.assertEqual(a.count("use_head_node"), 1)
        self.assertIn("head_serial_port:=/dev/y", a)


if __name__ == "__main__":
    unittest.main()
