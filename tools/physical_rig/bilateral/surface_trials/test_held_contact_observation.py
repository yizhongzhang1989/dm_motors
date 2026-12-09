import unittest
import numpy as np
from held_contact_observation import assess, observe, BIN


class HeldObservation(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(0., 26.001, .008)
        self.series = {channel+'_'+axis: np.column_stack((self.t, np.zeros(len(self.t))))
                       for channel in ['native', 'output'] for axis in 'ABC'}
        for name in ['B_reported', 'B_effort']:
            self.series[name] = np.column_stack((self.t, np.full(len(self.t), -.1)))
        self.contract = dict(required_observation_gap_s=.02,
            native_range_limits_rad={a: 2*BIN for a in 'ABC'},
            output_range_limits_rad={a: (.0032 if a == 'B' else 2*BIN) for a in 'ABC'},
            same_channel_loaded_envelopes=dict(native_absolute=[-.01, .01], output_absolute=[-.01, .01]),
            load_direction_B=-1, load_threshold_Nm=.02, minimum_loaded_sample_fraction=.9)

    def score(self):
        return assess(self.series, window=[24., 26.], quiet_window=[.5, 2.5], contract=self.contract)

    def test_strict_constant_passes(self):
        self.assertTrue(self.score()['held_contact_evidence_supported'])

    def test_bounded_irregular_reference_variation(self):
        # Predefined repeated noncoherent samples; extrema exceed two native bins.
        rng = np.random.default_rng(401)
        y = rng.uniform(-1.15*BIN, 1.15*BIN, len(self.t))
        self.series['output_A'][:, 1] = y
        r = self.score()
        self.assertFalse(r['strict_original']['held_contact_evidence_supported'])
        self.assertTrue(r['held_contact_evidence_supported'])

    def test_drift_rejected(self):
        self.series['output_A'][:, 1] = np.where(self.t >= 24, (self.t-24)*2*BIN, 0)
        self.assertFalse(self.score()['held_contact_evidence_supported'])

    def test_oscillation_rejected_even_with_same_quiet(self):
        for f in [1., 5., 10., 27., 45.]:
            self.series['output_A'][:, 1] = 1.4*BIN*np.sin(2*np.pi*f*self.t)
            self.assertFalse(self.score()['held_contact_evidence_supported'], f)

    def test_spike_not_filtered_away(self):
        self.series['output_A'][-30, 1] = 5*BIN
        self.assertFalse(self.score()['held_contact_evidence_supported'])

    def test_missing_quiet_or_held_rejected(self):
        original = self.series['output_A'].copy()
        for lo, hi in [(1., 1.1), (25., 25.1)]:
            self.series['output_A'] = original[(self.t < lo) | (self.t > hi)]
            self.assertFalse(self.score()['held_contact_evidence_supported'])

    def test_no_load_or_native_motion_rejected(self):
        self.series['B_effort'][:, 1] = 0.
        self.assertFalse(self.score()['held_contact_evidence_supported'])
        self.series['B_effort'][:, 1] = -.1
        self.series['native_C'][-20, 1] = 3*BIN
        self.assertFalse(self.score()['held_contact_evidence_supported'])

    def test_invalid_clocks_and_reference_rejected(self):
        with self.assertRaises(ValueError):
            observe(np.array([[1., 0.], [1., 0.]]), [0., 2.])
        with self.assertRaises(ValueError):
            observe(self.series['output_A'], [0., 1.])


if __name__ == '__main__':
    unittest.main()
