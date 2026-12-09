import unittest

from fixed_direction_release import derive_binding
from withdrawal_evidence_roles import evidence_deadline, MONITOR_ROLE, PARENT_ROLE


class FixedDirectionTests(unittest.TestCase):
    def binding(self, direction=1, **kwargs):
        return derive_binding(protocol='test_fixed26', face='free', direction_c=direction)(100., **kwargs)

    def test_both_directions_preserve_fixed_endpoint(self):
        for direction in (-1, 1):
            b = self.binding(direction)
            self.assertIsNone(b.tick(125.999))
            b.transition(126.001)
            self.assertEqual(b.plan_end, 126.)
            self.assertFalse(b.report()['verified']['motion_witness'])
            self.assertFalse(b.report()['verified']['contact_witness'])

    def test_wrong_direction_face_and_window_rejected(self):
        for direction in (-1, 1):
            for args in [dict(direction_c=-direction), dict(direction_c=True),
                         dict(face='other'), dict(windows=())]:
                with self.assertRaises(ValueError):
                    self.binding(direction, **args)

    def test_deadlines_and_role_limits_preserved(self):
        for deadline in set((.004, evidence_deadline(MONITOR_ROLE), evidence_deadline(PARENT_ROLE))):
            b = self.binding(evidence_deadline=deadline)
            b.transition(126. + deadline / 2)
            with self.assertRaises(ValueError):
                self.binding(evidence_deadline=deadline).transition(126. + deadline + .0001)
        with self.assertRaises(ValueError):
            self.binding(evidence_deadline=.021)
        with self.assertRaises(ValueError):
            self.binding().transition(125.999)

    def test_bad_clock_latches_failure(self):
        for now in (float('nan'), float('inf'), 99.):
            b = self.binding()
            with self.assertRaises(ValueError):
                b.tick(now)
            with self.assertRaises(ValueError):
                b.tick(126.)

    def test_no_dynamic_release_or_missing_transition(self):
        with self.assertRaises(ValueError):
            self.binding().propose({}, 101.)
        with self.assertRaises(ValueError):
            self.binding().tick(126.005)

    def test_invalid_selection_and_go_time(self):
        for direction in (True, 0, 1., None):
            with self.assertRaises(ValueError):
                derive_binding(protocol='test', face='free', direction_c=direction)
        binding = derive_binding(protocol='test', face='free', direction_c=1)
        with self.assertRaises(ValueError):
            binding(float('nan'))


if __name__ == '__main__':
    unittest.main()
