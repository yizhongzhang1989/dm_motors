import unittest

from monitor_cpu_pacer import LoopPacer


class Clock:
    def __init__(self):
        self.wall = self.cpu = 0
        self.sleeps = []

    def work(self, wall, cpu=None):
        self.wall += wall
        self.cpu += wall if cpu is None else cpu

    def sleep(self, seconds):
        ns = round(seconds*1e9)
        self.sleeps.append(ns)
        self.wall += ns


class CpuPacerTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.p = LoopPacer(lambda: self.clock.wall, self.clock.sleep,
                           lambda: self.clock.cpu)

    def test_normal_cycle_keeps_one_ms_floor(self):
        self.p.begin(); self.clock.work(300_000); self.p.finish(True)
        self.assertEqual(self.clock.sleeps, [700_000])

    def test_cpu_overrun_still_reserves_headroom(self):
        self.p.begin(); self.clock.work(1_200_000); self.p.finish(True)
        self.assertEqual(self.clock.sleeps, [300_000])
        self.assertEqual(self.p.cpu_budget_waits, 1)

    def test_withdrawal_and_stop_bypass_budget_wait(self):
        self.p.begin(); self.clock.work(1_200_000); self.p.finish(False)
        self.assertEqual(self.clock.sleeps, [])
        self.assertEqual(self.p.bypassed, 1)

    def test_off_cpu_delay_does_not_add_sleep_debt(self):
        self.p.begin(); self.clock.work(3_000_000, 500_000)
        self.assertFalse(self.p.finish(True))
        self.p.begin(); self.clock.work(300_000); self.p.finish(True)
        self.assertEqual(self.clock.sleeps, [700_000])

    def test_long_callback_wait_is_capped(self):
        self.p.begin(); self.clock.work(10_000_000); self.p.finish(True)
        self.assertEqual(self.clock.sleeps, [1_000_000])
        self.assertEqual(self.p.capped_waits, 1)

    def test_cpu_regression_and_missing_begin_rejected(self):
        with self.assertRaises(ValueError): self.p.finish(True)
        self.p.begin(); self.clock.work(100, -1)
        with self.assertRaises(ValueError): self.p.finish(True)

    def test_no_wait_budget_accumulates_after_bypass(self):
        for _ in range(5):
            self.p.begin(); self.clock.work(2_000_000); self.p.finish(False)
        self.p.begin(); self.clock.work(300_000); self.p.finish(True)
        self.assertEqual(self.clock.sleeps, [700_000])


if __name__ == '__main__':
    unittest.main()
