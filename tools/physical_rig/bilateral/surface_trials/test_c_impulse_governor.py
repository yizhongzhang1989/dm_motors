import unittest
from types import SimpleNamespace
from c_impulse_governor import govern


def guard(integral=0, code=1):
    return SimpleNamespace(enabled_at=0, disabled_at=None, last_tx=0,
                           code_time=integral, signed_code=code)


class GovernorTest(unittest.TestCase):
    def test_interior_and_symmetric_prediction(self):
        for code in (2046, 2047, 2048, 2049):
            self.assertEqual(govern(code, guard(), 0)[0], code)
        self.assertEqual(govern(2049, guard(10_000_000), 0)[0], 2047)
        self.assertEqual(govern(2046, guard(-10_000_000), 0)[0], 2048)
        self.assertEqual(govern(2049, guard(0), 0)[0], 2049)
        self.assertEqual(govern(2049, guard(1), 0)[0], 2047)

    def test_held_code_estimate_and_reducing_command(self):
        g = guard(8_000_000, 3)
        selected, witness = govern(2049, g, 2_000_000)
        self.assertEqual(selected, 2047)
        self.assertEqual(witness['current_estimate'], 14_000_000)
        self.assertEqual(witness['predicted'], 26_000_000)
        self.assertEqual(govern(2046, g, 2_000_000)[0], 2046)
        self.assertEqual(g.code_time, 8_000_000)

    def test_inactive_and_invalid_inputs_rejected(self):
        g = guard()
        for code, now in [(2045, 0), (2049, -1), (2049, True)]:
            with self.assertRaises(ValueError):
                govern(code, g, now)
        g.disabled_at = 1
        with self.assertRaises(ValueError):
            govern(2049, g, 2)


if __name__ == '__main__':
    unittest.main()
