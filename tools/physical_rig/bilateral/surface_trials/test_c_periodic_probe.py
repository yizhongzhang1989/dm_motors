import unittest
from c_periodic_probe import (CommandImpulseGuard, frame, torque_code, target,
                              POINTS, PREFIX_TICKS, STEP_NS, BUDGET_CODE_NS)


class PeriodicProbeTest(unittest.TestCase):
    def enabled(self):
        g = CommandImpulseGuard()
        g.observe(frame(2047), 0, 0)
        g.observe([255] * 7 + [252], 100_000, 100_000)
        return g

    def test_exact_finite_impulse_and_first_moment(self):
        values = [2 * torque_code(i) - 4095 for i in range(POINTS)]
        self.assertEqual(sum(values), 2)  # Explicit startup compensation.
        self.assertEqual(sum((2 * i + 1) * v for i, v in enumerate(values)), 4)
        excite = values[PREFIX_TICKS:]
        self.assertEqual(sum(excite), 0)
        self.assertEqual(sum((2 * i + 1) * v for i, v in enumerate(excite)), 0)
        self.assertEqual(len(values), 6146)
        for i in range(POINTS):
            self.assertEqual(int((target(i)['torque'] + 10) * 4095 / 20), torque_code(i))
        for bad in (-1, POINTS, True, 1.0):
            with self.assertRaises(ValueError):
                torque_code(bad)

    def test_cumulative_actual_timing_and_expired_neutral(self):
        g = self.enabled()
        g.observe(frame(2049), 2_000_000, 2_000_000)
        g.observe(frame(2046), 8_000_000, 8_000_000)
        g.observe(frame(2047), 14_000_000, 14_000_000)
        g.observe([255] * 7 + [253], 20_000_000, 20_000_000)
        self.assertEqual(g.code_time, -1_900_000 + 18_000_000 - 18_000_000 - 6_000_000)
        self.assertFalse(g.check(1_000_000_000)['stop'])
        with self.assertRaises(ValueError):
            g.observe(frame(2047), 21_000_000, 21_000_000)

    def test_budget_boundary_and_unknown_next_command(self):
        g = self.enabled()
        g.code_time = BUDGET_CODE_NS
        self.assertFalse(g.check(g.last_tx)['stop'])
        # Bound includes an unseen next frame, not just the previous neutral.
        self.assertEqual(g.check(g.last_tx + 1)['reason'], 'command_impulse')

    def test_balance_survives_many_cycles_without_float_drift(self):
        g = self.enabled()
        for i in range(POINTS):
            t = 2_000_000 + i * STEP_NS
            g.observe(frame(torque_code(i)), t, t)
            self.assertFalse(g.check(t + 1_900_000)['stop'])
        g.observe([255] * 7 + [253], 2_000_000 + POINTS * STEP_NS,
                  2_000_000 + POINTS * STEP_NS)
        self.assertEqual(g.code_time, -1_900_000 + 4_000_000)

    def test_rejects_missing_preload_nonzero_gains_and_reenable(self):
        with self.assertRaises(ValueError):
            CommandImpulseGuard().observe([255] * 7 + [252], 0, 0)
        g = self.enabled()
        bad = frame(2049); bad[5] = 1
        with self.assertRaises(ValueError):
            g.observe(bad, 2_000_000, 2_000_000)
        with self.assertRaises(ValueError):
            g.observe([255] * 7 + [252], 2_000_000, 2_000_000)

    def test_rejects_delayed_observer_and_duplicate(self):
        g = self.enabled()
        with self.assertRaises(ValueError):
            g.observe(frame(2047), 2_000_000, 6_000_001)
        with self.assertRaises(ValueError):
            g.observe(frame(2047), 2_000_000, 2_000_000)

    def test_missing_first_target_is_separate_from_impulse_budget(self):
        g = self.enabled()
        for t in range(2_100_000, 20_100_001, 2_000_000):
            g.observe(frame(2047), t, t)
        self.assertFalse(g.check(20_100_000)['stop'])
        self.assertEqual(g.check(20_100_001)['reason'], 'no_first_target')


if __name__ == '__main__':
    unittest.main()
