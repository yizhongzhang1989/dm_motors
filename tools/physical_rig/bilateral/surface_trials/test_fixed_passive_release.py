import unittest

from fixed_passive_release import FACE, Observation, ReleaseBinding
from withdrawal_evidence_roles import MONITOR_ROLE, PARENT_ROLE, evidence_deadline

BOUND_DEADLINES = tuple({.004, evidence_deadline(MONITOR_ROLE),
                        evidence_deadline(PARENT_ROLE)})


class FixedPassiveReleaseTest(unittest.TestCase):
    def test_both_directions_keep_fixed_endpoint(self):
        for direction in (-1, 1):
            for deadline in BOUND_DEADLINES:
                with self.subTest(direction=direction, deadline=deadline):
                    binding = ReleaseBinding(100., direction_c=direction,
                                             evidence_deadline=deadline)
                    self.assertIsNone(binding.tick(125.999))
                    evidence = binding.tick(126.)
                    self.assertFalse(evidence['motion_witness'])
                    self.assertFalse(evidence['contact_witness'])
                    self.assertEqual(binding.plan_end, 126.)
                    binding.transition(126. + deadline / 2)
                    binding.tick(127.)

    def test_early_and_missing_transition_rejected(self):
        for direction in (-1, 1):
            for deadline in BOUND_DEADLINES:
                with self.assertRaises(ValueError):
                    ReleaseBinding(100., direction_c=direction,
                                   evidence_deadline=deadline).transition(125.999)
                with self.assertRaises(ValueError):
                    ReleaseBinding(100., direction_c=direction,
                                   evidence_deadline=deadline).tick(126. + deadline + .000001)

    def test_unbound_protocol_and_motion_selection_rejected(self):
        for direction in (0, 2, True, -1., None):
            with self.assertRaises(ValueError):
                ReleaseBinding(100., direction_c=direction)
        with self.assertRaises(ValueError):
            ReleaseBinding(100., face='free_longstroke_finite26', direction_c=-1)
        binding = ReleaseBinding(100., face=FACE, direction_c=-1)
        with self.assertRaises(ValueError):
            binding.witness.observe(Observation(3, 1, 100., 100., 0., True, True),
                                    select_event=True)
        with self.assertRaises(ValueError):
            binding.propose({}, 125.)


if __name__ == '__main__':
    unittest.main()
