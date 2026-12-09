"""Reject unmatched or enabled entry poses before a paired physical call."""
import copy
import unittest
import numpy as np
from score_unloaded_baseline import returned_pose
from unloaded_burden_evidence import POSITION_BIN


class ReturnTests(unittest.TestCase):
    def setUp(self):
        t = np.arange(-.01, .42, .002)
        self.data = dict(samples={}, loader_audit=dict(registered_offsets={1: .03, 3: -.02}))
        self.fresh = dict(snapshot={})
        for axis, port, native in ((1, '8081', 6.4), (3, '8088', 7.7)):
            q = native+self.data['loader_audit']['registered_offsets'][axis]
            self.data['samples'][axis] = np.column_stack((t, np.full(len(t), q),
                np.zeros(len(t)), np.zeros(len(t)), np.full(len(t), 24.)))
            self.fresh['snapshot'][port] = dict(state=dict(native_position=native,
                phase=0, status=0, target_active=False, active_source=''))

    def test_native_reference_uses_actual_registered_offset(self):
        r = returned_pose(self.data, self.fresh)
        self.assertTrue(r['passed'])
        self.assertAlmostEqual(r['axes']['1']['initial_native_median'], 6.4)

    def test_boundary_and_single_axis_excess(self):
        for port in ('8081', '8088'):
            f = copy.deepcopy(self.fresh)
            f['snapshot'][port]['state']['native_position'] += 2*POSITION_BIN
            self.assertTrue(returned_pose(self.data, f)['passed'])
            f['snapshot'][port]['state']['native_position'] += POSITION_BIN
            self.assertFalse(returned_pose(self.data, f)['passed'])

    def test_aligned_enabled_axis_is_rejected(self):
        self.fresh['snapshot']['8088']['state']['target_active'] = True
        self.assertFalse(returned_pose(self.data, self.fresh)['passed'])


if __name__ == '__main__':
    unittest.main()
