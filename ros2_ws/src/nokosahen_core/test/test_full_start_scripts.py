"""フル起動スクリプト(scripts/full_boot.sh, scripts/pc/full_start.ps1, scripts/pc/起動_フル.bat)と、
stop_everything.sh の「頭・腕ノード/tcp_forward の停止」のテスト(2026-12-05)。実機・ネットワークにはつながない。
bash系はLinux(WSL)のbashが必要(無ければskip)。PowerShellの構文検査は、Windowsのpowershellが必要(無ければskip)。
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
SCRIPTS = REPO / "scripts"
FULL_BOOT = SCRIPTS / "full_boot.sh"
STOP_ALL = SCRIPTS / "stop_everything.sh"
PS1 = SCRIPTS / "pc" / "full_start.ps1"
BAT = SCRIPTS / "pc" / "起動_フル.bat"
NEW_FILES = [FULL_BOOT, PS1, BAT]
HAVE_BASH = (not sys.platform.startswith("win")) and all(shutil.which(c) for c in ("bash", "pgrep", "sleep"))


class FileFormatTest(unittest.TestCase):
    def test_encodings(self):
        for p in (FULL_BOOT, STOP_ALL):
            self.assertNotIn(b"\r\n", p.read_bytes(), f"{p.name} は LF")
        raw = PS1.read_bytes()
        self.assertTrue(raw.startswith(b"\xef\xbb\xbf"), "ps1 は UTF-8 BOM つき")
        self.assertEqual(raw.count(b"\n"), raw.count(b"\r\n"), "ps1 は CRLF")
        braw = BAT.read_bytes()
        self.assertEqual(braw.count(b"\n"), braw.count(b"\r\n"), "bat は CRLF")
        braw.decode("ascii")  # bat は ASCII だけ(文字コードの問題を避ける)
        self.assertIn(b"full_start.ps1", braw)
        self.assertIn(b"pause", braw)

    def test_no_pkill_f_and_no_secrets(self):
        for p in NEW_FILES + [STOP_ALL]:
            t = p.read_text(encoding="utf-8-sig")
            code = "\n".join(l for l in t.splitlines() if not l.lstrip().startswith("#"))
            self.assertIsNone(re.search(r"\bpkill\b", code), f"{p.name}: pkill を使わない")
            self.assertIsNone(re.search(r"\bkillall\b", code), p.name)
        for p in NEW_FILES:
            t = p.read_text(encoding="utf-8-sig")
            self.assertIsNone(re.search(r"sudo\b", "\n".join(l for l in t.splitlines() if not l.lstrip().startswith("#"))), f"{p.name}: sudo を使わない")
            for bad in (".nokosahen_secrets", "secrets.yaml", ".env", "password", "passwd", "Password", "PASSWORD", "-p '"):
                self.assertNotIn(bad, t, f"{p.name}: {bad}")

    def test_ps1_syntax(self):
        ps = shutil.which("powershell") or shutil.which("pwsh")
        if not ps:
            self.skipTest("PowerShellが無い")
        cmd = ("$e=$null;$t=$null;[void][System.Management.Automation.Language.Parser]::ParseFile('%s',[ref]$t,[ref]$e);"
               "if($e.Count -gt 0){$e|%%{$_.Message};exit 1}" % str(PS1).replace("'", "''"))
        r = subprocess.run([ps, "-NoProfile", "-Command", cmd], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

    def test_ps1_dry_run(self):
        ps = shutil.which("powershell") or shutil.which("pwsh")
        if not ps:
            self.skipTest("PowerShellが無い")
        r = subprocess.run([ps, "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", str(PS1), "-DryRun", "-Deploy"],
                           capture_output=True, timeout=60)
        out = r.stdout.decode("utf-8", "replace")
        self.assertEqual(r.returncode, 0, out)
        for w in ("full_boot.sh", "deploy_jetson1.sh", "ProxyCommand", "start_uno_gateway.sh", "ドライラン"):
            self.assertIn(w, out)

    def test_ps1_rejects_bad_head(self):
        ps = shutil.which("powershell") or shutil.which("pwsh")
        if not ps:
            self.skipTest("PowerShellが無い")
        r = subprocess.run([ps, "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", str(PS1), "-DryRun", "-Head", "bogus"],
                           capture_output=True, timeout=60)
        self.assertEqual(r.returncode, 64)


@unittest.skipUnless(HAVE_BASH, "Linuxのbashが無い")
class FullBootShellTest(unittest.TestCase):
    def test_syntax(self):
        for p in (FULL_BOOT, STOP_ALL):
            r = subprocess.run(["bash", "-n", str(p)], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, p.name + r.stderr)

    def test_dry_run_and_help(self):
        env = dict(os.environ, HOME=tempfile.mkdtemp())
        r = subprocess.run(["bash", str(FULL_BOOT), "--dry-run", "--head", "socket://198.51.100.3:5004"], capture_output=True, text=True, env=env, timeout=30)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        for w in ("stop_everything.sh", "start_all.sh full --yes", "--no-stop", "tcp_forward.py", "docker restart", "start_uno_gateway.sh", "readings"):
            self.assertIn(w, r.stdout)
        self.assertFalse((Path(env["HOME"]) / "full_boot.log").exists(), "ドライランはログも作らない")
        r = subprocess.run(["bash", str(FULL_BOOT), "--bogus"], capture_output=True, text=True, env=env)
        self.assertEqual(r.returncode, 64)
        r = subprocess.run(["bash", str(FULL_BOOT), "--head", "bogus", "--dry-run"], capture_output=True, text=True, env=env)
        self.assertEqual(r.returncode, 64)

    def test_requires_yes_without_tty(self):
        env = dict(os.environ, HOME=tempfile.mkdtemp())
        r = subprocess.run(["bash", str(FULL_BOOT)], capture_output=True, text=True, env=env, stdin=subprocess.DEVNULL, timeout=30)
        self.assertEqual(r.returncode, 3, r.stdout + r.stderr)
        self.assertIn("--yes", r.stdout)


@unittest.skipUnless(HAVE_BASH, "Linuxのbashが無い")
class StopEverythingOrphansTest(unittest.TestCase):
    """ダミーのプロセスで、頭・腕ノードと tcp_forward だけが、PID指定で止まることを確かめる。"""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.home = Path(self.tmp.name)
        sd = self.home / "mirs2603_nokosahen" / "scripts"
        sd.mkdir(parents=True)
        (sd / "stop_robot.sh").write_text("#!/usr/bin/env bash\nexit 0\n")   # ROS側はダミー
        self.procs = []

    def tearDown(self):
        for p in self.procs:
            try:
                p.kill(); p.wait(timeout=5)
            except Exception:  # noqa: BLE001
                pass

    def spawn(self, name):
        p = subprocess.Popen(["bash", "-c", f"exec -a '{name}' sleep 120"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.procs.append(p)
        return p

    def test_stops_head_node_and_forwarder_but_not_bystanders(self):
        head = self.spawn("/home/u/ws/install/nokosahen_core/lib/nokosahen_core/head_serial_node --ros-args -p port:=socket://198.51.100.3:5004")
        orphan = self.spawn("/usr/bin/python3 /opt/x/lib/nokosahen_core/head_serial_node")
        fwd = self.spawn("python3 /home/u/tcp_forward.py --listen 0.0.0.0:8200 --to 198.51.100.3:8200")
        vim = self.spawn("vim /home/u/head_serial_node.py")
        tail = self.spawn("tail -f /home/u/tcp_forward.log")
        time.sleep(0.8)
        r = subprocess.run(["bash", str(STOP_ALL)], capture_output=True, text=True, timeout=120, env=dict(os.environ, HOME=str(self.home)))
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        for p in (head, orphan, fwd):
            self.assertIsNotNone(p.poll(), "止まっていない: " + r.stdout)
        self.assertIsNone(vim.poll(), "エディタ(head_serial_node.py)を巻き込んだ")
        self.assertIsNone(tail.poll(), "tail(tcp_forward.log)を巻き込んだ")
        self.assertIn("killed head_serial_node", r.stdout)
        self.assertIn("killed tcp_forward", r.stdout)

    def test_nothing_running_is_ok(self):
        r = subprocess.run(["bash", str(STOP_ALL)], capture_output=True, text=True, timeout=120, env=dict(os.environ, HOME=str(self.home)))
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("動いていません", r.stdout)


if __name__ == "__main__":
    unittest.main(verbosity=1)
