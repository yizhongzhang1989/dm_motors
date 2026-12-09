import unittest
from types import SimpleNamespace
from c_impulse_balance import CycleImpulseBalance, WINDOW_NS
from c_periodic_probe import POINTS, PREFIX_TICKS, PHASE_TICKS, torque_code


def sample(t, impulse, code, enabled=0):
    return SimpleNamespace(enabled_at=enabled, disabled_at=None, last_tx=t,
                           code_time=impulse, signed_code=code)


class BalanceTest(unittest.TestCase):
    def test_exact_linear_integral_and_clipped_window(self):
        b = CycleImpulseBalance()
        b.record(sample(0, 0, 1))
        w = WINDOW_NS
        b.record(sample(w//2, w//2, -3))
        b.record(sample(5*w//4, -7*w//4, 1))
        # Clipped window [w/4,5w/4], integrating two linear segments.
        self.assertEqual(b.mean_integral(), (-3*w*w//4, 2*w))
        b.record(sample(7*w//4, -5*w//4, 1))
        self.assertEqual(b.mean_integral(), (-5*w*w//2, 2*w))

    def test_no_history_no_change_and_finite_end(self):
        b = CycleImpulseBalance()
        self.assertEqual([b.code(i) for i in range(POINTS)], [torque_code(i) for i in range(POINTS)])
        with self.assertRaises(ValueError):
            b.code(POINTS)

    def test_one_reduced_point_per_cycle_for_each_sign(self):
        for sign, phase, code in [(1, 0, 2048), (-1, 15, 2047)]:
            b = CycleImpulseBalance()
            b.record(sample(0, 0, sign))
            b.record(sample(WINDOW_NS, sign * WINDOW_NS, sign))
            count = PREFIX_TICKS + 4*PHASE_TICKS
            actual = [b.code(i) for i in range(count)]
            changed = [i for i in range(count) if actual[i] != torque_code(i)]
            self.assertEqual(changed, [2 + phase])
            self.assertEqual(actual[2 + phase], code)
            self.assertTrue(all(v in (2046, 2047, 2048, 2049) for v in actual))

    def test_discontinuous_or_duplicate_ledger_rejected(self):
        b = CycleImpulseBalance()
        with self.assertRaises(ValueError):
            b.record(sample(1, 0, 1))
        b.record(sample(0, 0, 1))
        for item in [sample(0, 0, 1), sample(3, 4, -1)]:
            with self.assertRaises(ValueError):
                b.record(item)
        b.code(0)
        for index in (0, 2, True, 1.0):
            with self.assertRaises(ValueError):
                b.code(index)

    def test_redundant_stop_does_not_extend_balance_ledger(self):
        b = CycleImpulseBalance()
        b.record(sample(0, 0, 1))
        disabled = sample(10, 10, 1)
        disabled.disabled_at = 10
        b.record(disabled)
        disabled.last_tx = 20
        b.record(disabled)
        self.assertEqual(list(b.samples), [(0, 0, 1)])


if __name__ == '__main__':
    unittest.main()
