import unittest

import contact_approach_hold as plan
from fixed_held_release import Observation, ReleaseBinding, Witness


class ApproachTests(unittest.TestCase):
    def test_entry_covers_measured_pose_and_rejects_wrong_geometry(self):
        current = {1: 2.8285884857177734, 2: -334.42041015625, 3: 11.353650093078613}
        self.assertFalse(plan.entry(current)['hardware_admission'])
        for axis, value in ((2, plan.LOWER+.1), (2, plan.LOWER+.35),
                            (1, -12.2), (3, 12.2), (3, float('nan'))):
            bad = dict(current); bad[axis] = value
            with self.assertRaises(ValueError):
                plan.entry(bad)

    def test_complete_slow_plan_and_two_exact_plateaus(self):
        targets = [plan.target_at(i, 62530) for i in range(13001)]
        codes = [int((v['position']+12.5)*65535/25) for v in targets]
        self.assertEqual(codes[0], 62530)
        self.assertEqual(codes[-1]-codes[0], round(.34/plan.POSITION_BIN))
        self.assertTrue(all(b >= a for a, b in zip(codes, codes[1:])))
        self.assertLessEqual(max(b-a for a,b in zip(codes,codes[1:])), 1)
        self.assertEqual(len(set(codes[4500:6501])), 1)
        self.assertEqual(len(set(codes[8500:])), 1)
        self.assertNotEqual(codes[4500], codes[8500])
        self.assertTrue(all(v['kp'] == 82.5*500/4095 and v['kd'] == 164.5*5/4095
                            and v['velocity'] == v['torque'] == 0 for v in targets))

    def test_selected_contact_depth_and_directional_bounds(self):
        for axis, origin in ((1,2.8),(2,plan.LOWER+.263),(3,11.35)):
            lo, hi = plan.position_bounds(axis,origin)
            for p in (lo,hi,origin): plan.check_position(axis,p,origin)
            for p in (lo-1e-8,hi+1e-8,float('nan')):
                with self.assertRaises(ValueError):plan.check_position(axis,p,origin)
        plan.check_position(2,plan.LOWER-.04,plan.LOWER+.263)
        with self.assertRaises(ValueError):
            plan.check_position(2,plan.LOWER-.05001,plan.LOWER+.263)

    def test_invalid_plan_values_and_native_wrap_rejected(self):
        for index,anchor in ((True,62530),(-1,62530),(13001,62530),(0,True),(13000,65500)):
            with self.assertRaises(ValueError):plan.target_at(index,anchor)
        for t in (-1,26.001,float('nan')):
            with self.assertRaises(ValueError):plan.displacement(t)


class HeldReleaseTests(unittest.TestCase):
    def test_fixed_endpoint_has_no_contact_or_motion_credit(self):
        b = ReleaseBinding(100.)
        self.assertIsNone(b.tick(125.999))
        b.transition(126.001)
        b.tick(131.)
        self.assertEqual(b.event_time,126.)
        self.assertFalse(b.verified['motion_witness'])
        self.assertFalse(b.verified['contact_witness'])

    def test_early_late_missing_regressed_and_motion_events_rejected(self):
        for t in (125.999,126.00401):
            with self.assertRaises(ValueError):ReleaseBinding(100.).transition(t)
        with self.assertRaises(ValueError):ReleaseBinding(100.).tick(126.00401)
        b=ReleaseBinding(100.);b.tick(101.)
        with self.assertRaises(ValueError):b.tick(100.999)
        with self.assertRaises(ValueError):ReleaseBinding(100.).propose({},124.)

    def test_stationary_B_and_moving_AB_never_select_an_early_release(self):
        for moving_b in (False,True):
            w=Witness(100.)
            for j in range(120):
                t=123.3+j*.002
                for axis in (1,2,3):
                    p=0. if axis==2 and not moving_b else j*.001*(1 if axis==3 else -1)
                    self.assertIsNone(w.observe(Observation(axis,j+1,t,t+axis*.00001,p,True,True)))

    def test_bad_observation_and_wrong_trial_binding_rejected(self):
        w=Witness(100.)
        row=Observation(2,1,101.,101.001,0.,True,True);w.observe(row)
        with self.assertRaises(ValueError):w.observe(row)
        for kw in (dict(face='unloaded'),dict(direction_c=-1),dict(direction_c=True),dict(windows=((.02,1,5),))):
            with self.assertRaises(ValueError):ReleaseBinding(100.,**kw)


if __name__ == '__main__':
    unittest.main()
