import math
import unittest

from ab_native_gain_envelope import derive, requested_velocity_ok, active_wire_tuple_ok


class GainEnvelopeTests(unittest.TestCase):
    def test_selected_gain_codes_and_common_ratios(self):
        for local, coupling, code, ratio in [
                (.5, 0., 409, 0.), (.5, .15, 655, .375),
                (.5, .25, 819, .5), (.5, .35, 982, 7/12),
                (1.5, .35, 1801, 7/22)]:
            envelope = derive(dict(local_damping=local, coupling_damping=coupling))
            self.assertEqual(envelope['kd_code'], code)
            self.assertAlmostEqual(envelope['common_velocity_ratio'], ratio)

    def test_original_d025_bounds_are_unchanged(self):
        envelope = derive(dict(local_damping=.5, coupling_damping=.25))
        self.assertEqual(envelope['requested_velocity_limit'], .5*(.5+50/4095))
        self.assertEqual(envelope['decoded_velocity_limit'], (.5/1.)*(.5+50/4095)+100/4095)

    def test_raw_tuple_requires_selected_gain_and_velocity_bound(self):
        for coupling, code in [(.15, 655), (.25, 819), (.35, 982)]:
            envelope = derive(dict(local_damping=.5, coupling_damping=coupling))
            codes = [32767, 2047, 0, code, 2047]
            limit = envelope['decoded_velocity_limit']
            for value in [-limit, 0., limit]:
                self.assertTrue(active_wire_tuple_ok(codes, [0., value, 0., code*5/4095, 0.], envelope))
            for value in [-limit-1e-6, limit+1e-6, math.nan, math.inf]:
                self.assertFalse(active_wire_tuple_ok(codes, [0., value, 0., 0., 0.], envelope))
            for index, value in [(2, 1), (2, False), (3, code+1), (3, code-1), (3, True)]:
                changed = list(codes); changed[index] = value
                self.assertFalse(active_wire_tuple_ok(changed, [0.]*5, envelope))
            if code != 819:
                self.assertFalse(active_wire_tuple_ok([32767, 2047, 0, 819, 2047], [0.]*5, envelope))

    def test_requested_velocity_and_zero_coupling(self):
        envelope = derive(dict(local_damping=.5, coupling_damping=.15))
        limit = .375*(.5+50/4095)
        self.assertTrue(requested_velocity_ok(limit, envelope))
        self.assertFalse(requested_velocity_ok(limit+1e-6, envelope))
        self.assertFalse(requested_velocity_ok(math.nan, envelope))
        self.assertFalse(requested_velocity_ok(True, envelope))
        zero = derive(dict(local_damping=.5, coupling_damping=0.))
        self.assertTrue(requested_velocity_ok(0., zero))
        self.assertFalse(requested_velocity_ok(.001, zero))
        self.assertTrue(active_wire_tuple_ok([32767, 2047, 0, 409, 2047],
                                            [0., -50/4095, 0., 409*5/4095, 0.], zero))

    def test_invalid_or_extended_profile_parameters_rejected(self):
        for local, coupling in [(.249, .25), (1.501, .25), (.5, -.001),
                                (.5, .351), (.5, math.nan), (math.inf, .25),
                                (.5, True), ('.5', .25)]:
            with self.assertRaises(ValueError):
                derive(dict(local_damping=local, coupling_damping=coupling))


if __name__ == '__main__':
    unittest.main()
