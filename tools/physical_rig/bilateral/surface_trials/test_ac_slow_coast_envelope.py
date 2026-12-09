import unittest
from ac_slow_coast_profile import codes_at, target_at
from ac_slow_coast_envelope import (phase_allowed, target_allowed_axis,
                                  a_zero_witness, BASE_A)


class CoastEnvelopeTests(unittest.TestCase):
    def test_only_frozen_constant_A(self):
        self.assertEqual(codes_at(1, 0), codes_at(1, 15750))
        self.assertTrue(target_allowed_axis(target_at(1, 100), 1))
        for field, value in [('torque', .1), ('kd', .6), ('kp', .01), ('velocity', .01)]:
            row=target_at(1, 100); row[field]=value
            self.assertFalse(target_allowed_axis(row, 1))

    def test_C_trajectory_must_match_phase(self):
        self.assertTrue(phase_allowed(3, codes_at(3, 12500), 10., 35.))
        self.assertFalse(phase_allowed(3, codes_at(3, 12500), 10., 34.))
        self.assertFalse(phase_allowed(3, codes_at(3, 0), 10., 35.))
        self.assertFalse(phase_allowed(3, codes_at(3, 12500), None, 35.))
        self.assertTrue(phase_allowed(3, codes_at(3, 0), None, 10.))

    def test_zero_witness_preserves_fresh_raw_baseline(self):
        self.assertEqual(a_zero_witness([dict(time=10., codes=BASE_A)], 10.001)['A_codes'], list(BASE_A))
        for rows in ([], [dict(time=9.9, codes=BASE_A)],
                     [dict(time=10., codes=(32767, 2047, 0, 409, 2109))]):
            with self.assertRaises(ValueError): a_zero_witness(rows, 10.001)
