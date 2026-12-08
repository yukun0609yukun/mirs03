"""device_watchdog の長時間運用の不具合(fails が約1024超で OverflowError / ログ重大度切替 ValueError / 時計の飛び)の再現テスト。"""
import ast
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from nokosahen_core import device_watchdog_logic as L  # noqa: E402
from nokosahen_core.device_watchdog_logic import DeviceConfig, DeviceMachine, ProcessSpec, backoff_delay  # noqa: E402
from test_device_watchdog import FakeIo, lidar_cfg, run  # noqa: E402

PKG = Path(__file__).resolve().parents[1] / "nokosahen_core"


class BackoffOverflowTest(unittest.TestCase):
    def test_backoff_never_raises_and_is_capped(self):
        cfg = lidar_cfg()
        for fails in (1, 10, 1023, 1024, 1025, 1100, 100000, 10 ** 9):
            d = backoff_delay(cfg, fails)
            self.assertLessEqual(d, cfg.backoff_max_sec)
            self.assertGreaterEqual(d, 0.0)

    def _faulty(self, managed, fails):
        io = FakeIo()
        io.present = False                      # 繋がっていない機器
        cfg = lidar_cfg() if managed else lidar_cfg(process=ProcessSpec("cam"), action="report")
        m = DeviceMachine(cfg, io)
        m.fails = fails
        m.faults = fails
        return m, io, cfg

    def test_tick_with_huge_fails_managed_and_report_only(self):
        for managed in (True, False):
            for fails in (1100, 100000):
                m, io, cfg = self._faulty(managed, fails)
                run(m, io, 120, data=False)
                self.assertGreater(m.faults, 0)
                st = m.status()
                if st["next_attempt_in_s"] is not None:
                    self.assertLessEqual(st["next_attempt_in_s"], cfg.backoff_max_sec)

    def test_enter_fault_with_huge_fails(self):
        io = FakeIo(); io.pids = [50]
        m = DeviceMachine(lidar_cfg(), io)
        m.tick()
        m.fails = 5000
        m._enter_fault(io.now(), "test")
        self.assertLessEqual(m._next_attempt_at - io.now(), m.cfg.backoff_max_sec)


class LogSeverityTest(unittest.TestCase):
    def test_no_dynamic_log_dispatch(self):
        for fn in ("device_watchdog.py", "device_watchdog_logic.py"):
            tree = ast.parse((PKG / fn).read_text(encoding="utf-8"))
            for node in ast.walk(tree):
                if isinstance(node, ast.Call):
                    f = node.func
                    # getattr(...)(msg) / table[level](msg) でログ関数を切り替えない
                    if isinstance(f, ast.Call) and isinstance(f.func, ast.Name) and f.func.id == "getattr":
                        self.fail("%s:%d getattr(...)(...) による動的呼び出し" % (fn, node.lineno))
                    if isinstance(f, ast.Subscript):
                        self.fail("%s:%d 添字による関数呼び出し" % (fn, node.lineno))

    def test_real_io_log_uses_one_severity_per_call_site(self):
        """RealIo.log を、重大度を厳しく見張る偽loggerで呼ぶ。"""
        try:
            from nokosahen_core import device_watchdog as W
        except Exception as exc:  # ROS が無い環境
            self.skipTest("import 不可: %s" % exc)
        import inspect, sys as _s

        seen = {}

        class StrictLogger:
            def _rec(self, sev):
                fr = inspect.currentframe().f_back.f_back
                key = (fr.f_code.co_filename, fr.f_lineno)
                if seen.setdefault(key, sev) != sev:
                    raise ValueError("Logger severity cannot be changed between calls.")

            def info(self, m): self._rec("info")
            def warning(self, m): self._rec("warn")
            def error(self, m): self._rec("error")

        class Node:
            def get_logger(self): return StrictLogger()

        io = W.RealIo.__new__(W.RealIo)
        io.node = Node()
        for _ in range(3):
            for lv in ("info", "warn", "error", "info"):
                io.log(lv, "x")


class ClockJumpTest(unittest.TestCase):
    def test_wall_clock_not_used_for_elapsed(self):
        src = (PKG / "device_watchdog_logic.py").read_text(encoding="utf-8")
        self.assertNotIn("time.time(", src)
        for line in (PKG / "device_watchdog.py").read_text(encoding="utf-8").splitlines():
            if "time.time(" in line:
                self.assertIn('"stamp"', line)   # 表示用の時刻だけ

    def test_clock_jump_1970_to_2026_keeps_healthy(self):
        io = FakeIo(); io.t = 100.0
        io.pids = [50]; io.data_at = io.t
        m = DeviceMachine(lidar_cfg(), io)
        run(m, io, 40, data=True)
        self.assertEqual(m.state, L.HEALTHY)
        io.t += 1.78e9                           # 一度に約56年進む
        io.data_at = io.t
        m.tick()
        run(m, io, 10, data=True)
        self.assertEqual(m.state, L.HEALTHY)
        self.assertEqual(io.starts(), [])
        self.assertLess(m.status()["last_ok_age_s"], 5.0)

    def test_clock_jump_backwards_keeps_healthy(self):
        io = FakeIo(); io.t = 1.78e9
        io.pids = [50]; io.data_at = io.t
        m = DeviceMachine(lidar_cfg(), io)
        run(m, io, 40, data=True)
        io.t = 100.0
        io.data_at = io.t
        m.tick()
        run(m, io, 10, data=True)
        self.assertEqual(m.state, L.HEALTHY)


if __name__ == "__main__":
    unittest.main()
