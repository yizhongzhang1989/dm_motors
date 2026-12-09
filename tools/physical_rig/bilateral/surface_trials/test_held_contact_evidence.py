import copy
import unittest
import numpy as np
from held_contact_evidence import assess


class HeldEvidenceTests(unittest.TestCase):
    def setUp(self):
        self.contract = dict(required_observation_gap_s=.02,
            native_range_limits_rad=dict(A=.000763, B=.000763, C=.000763),
            output_range_limits_rad=dict(A=.000763, B=.0032, C=.000763),
            same_channel_loaded_envelopes=dict(native_absolute=[-334.682,-334.674],
                                               output_absolute=[-334.677,-334.663]),
            load_direction_B=-1, load_threshold_Nm=4*20/4095,
            minimum_loaded_sample_fraction=.9)
        time = np.linspace(24., 26., 1001)
        values = dict(native_A=6.2, native_B=-334.675, native_C=7.9,
                      output_A=6.2, output_B=-334.666, output_C=7.9,
                      B_reported=-.15, B_effort=-.12)
        self.series = {k:np.column_stack((time,np.full(len(time),v))) for k,v in values.items()}

    def result(self, data):
        return assess(data,window=[24.,26.],contract=self.contract)

    def test_held_B_needs_no_motion_but_both_load_channels(self):
        self.assertTrue(self.result(self.series)['held_contact_evidence_supported'])
        for channel in ['B_reported','B_effort']:
            bad = copy.deepcopy(self.series); bad[channel][:,1] = 0.
            self.assertFalse(self.result(bad)['held_contact_evidence_supported'])

    def test_unregistered_output_motion_and_missing_data_cannot_pass(self):
        bad = copy.deepcopy(self.series);bad['output_B'][:,1] += .02
        self.assertFalse(self.result(bad)['held_contact_evidence_supported'])
        bad = copy.deepcopy(self.series);bad['native_A'][500,1] += .002
        self.assertFalse(self.result(bad)['held_contact_evidence_supported'])
        bad = copy.deepcopy(self.series);bad['output_C'] = bad['output_C'][100:]
        self.assertFalse(self.result(bad)['held_contact_evidence_supported'])

    def test_nonfinite_or_reordered_observations_are_rejected(self):
        bad = copy.deepcopy(self.series);bad['native_B'][500,1] = float('nan')
        with self.assertRaises(ValueError):self.result(bad)
        bad = copy.deepcopy(self.series);bad['native_B'] = bad['native_B'][::-1]
        with self.assertRaises(ValueError):self.result(bad)


if __name__ == '__main__':unittest.main()
