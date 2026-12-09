import unittest
import numpy as np
from native_bracket_release_alignment import align, QUANTUM
from native_release_alignment import align as original


class BracketWitnessTests(unittest.TestCase):
    def streams(self, changing=False, following=.008):
        t = np.arange(-.004, 5.005, .002)
        a = np.c_[t, np.full(len(t), 1000*QUANTUM-12.5)]
        # A at 6ms sees B's preceding 0ms sample and a later original sample.
        tb = np.r_[t[t <= 0], following, t[t > following]]
        qb = np.full(len(tb), 2000, dtype=int)
        if changing:
            qb[tb >= following] += 1
        return {'A': a, 'B': np.c_[tb, qb*QUANTUM-12.5]}

    def test_equal_code_witness_preserves_every_event_and_value(self):
        streams = self.streams()
        grid, q, audit = align(streams, 0., 5.)
        self.assertTrue(audit['future_samples_used_for_qualification'])
        self.assertFalse(audit['future_sample_values_used'])
        self.assertFalse(audit['online_feedback_exemption'])
        self.assertEqual(len(audit['bracket_witnesses']), 1)
        self.assertTrue(all(np.all(values == 0) for values in q.values()))
        for samples in streams.values():
            self.assertTrue(set(samples[(samples[:, 0] >= 0) & (samples[:, 0] <= 5), 0]) <= set(grid))
        with self.assertRaises(ValueError):
            original(streams, 0., 5.)

    def test_changed_code_cannot_qualify_stale_observation(self):
        with self.assertRaisesRegex(ValueError, 'equal coherent'):
            align(self.streams(changing=True), 0., 5.)

    def test_witness_must_still_be_within_five_ms(self):
        with self.assertRaisesRegex(ValueError, 'equal coherent'):
            align(self.streams(following=.012), 0., 5.)

    def test_twenty_ms_source_gap_rejected_even_if_codes_equal(self):
        with self.assertRaisesRegex(ValueError, 'twenty milliseconds'):
            align(self.streams(following=.020), 0., 5.)

    def test_short_real_excursion_is_retained(self):
        data = self.streams()
        sample = np.flatnonzero(data['A'][:, 0] >= 1.)[0]
        data['A'][sample, 1] += 3*QUANTUM
        grid, q, _ = align(data, 0., 5.)
        self.assertEqual(q['A'][np.searchsorted(grid, data['A'][sample, 0])], 3*QUANTUM)
        self.assertEqual(np.count_nonzero(q['A']), 1)

    def test_future_changed_value_never_rewrites_earlier_value(self):
        data = self.streams()
        grid, q, _ = align(data, 0., 5.)
        data['B'][data['B'][:, 0] > 2., 1] += QUANTUM
        grid2, q2, _ = align(data, 0., 5.)
        np.testing.assert_array_equal(grid, grid2)
        for axis in q:
            np.testing.assert_array_equal(q[axis][grid <= 2], q2[axis][grid <= 2])

    def test_complete_coherent_data_matches_original_exactly(self):
        data = self.streams(following=.002)
        g, q, _ = original(data, 0., 5.)
        h, r, audit = align(data, 0., 5.)
        np.testing.assert_array_equal(g, h)
        for axis in q:
            np.testing.assert_array_equal(q[axis], r[axis])
        self.assertEqual(audit['bracket_witnesses'], [])

    def test_missing_end_and_distorted_code_rejected(self):
        for defect in ('missing', 'noncode'):
            with self.subTest(defect=defect):
                data = self.streams()
                if defect == 'missing':
                    data['B'] = data['B'][data['B'][:, 0] < 5.]
                else:
                    data['B'][300, 1] += .1*QUANTUM
                with self.assertRaises(ValueError):
                    align(data, 0., 5.)


if __name__ == '__main__':
    unittest.main()
