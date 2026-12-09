"""Wrong input, phase and release ordering must fail before physical use."""
import copy
import csv
from pathlib import Path
import unittest
from ac_balanced_frequency_profile import target_at, codes_at, encode, validate_plan
from ac_balanced_envelope import (a_target_allowed, target_allowed, wire_allowed,
    phase_allowed, target_phase_allowed, a_zero_witness)
from test_ac_independent_proof import ready, target, wire, encode as raw_encode


class BalancedInputTests(unittest.TestCase):
    def test_exact_frozen_plans(self):
        for a, label in [(1, 'A'), (3, 'C')]:
            with Path(__file__).with_name(label+'-plan.csv').open() as f:
                rows = list(csv.DictReader(f))
            validate_plan(rows, a)
            for i, row in enumerate(rows):
                t = target_at(a, i)
                self.assertEqual(encode(t), codes_at(a, i))
                self.assertTrue(target_phase_allowed(a, t, 10., 10.+i/500))

    def test_wrong_gains_force_phase_and_premature_preload(self):
        for changed in [dict(kp=.01), dict(kd=1.), dict(torque=1.), dict(mode=True),
                        dict(position=.0001), dict(velocity=.001), dict(torque=float('nan'))]:
            self.assertFalse(a_target_allowed(dict(target_at(1, 0), **changed)))
        self.assertFalse(target_allowed(target_at(3, 0), 53586))
        self.assertFalse(wire_allowed((54254,2047,164,0,2047),54254))
        self.assertFalse(phase_allowed(1,codes_at(1,1000),None,10.))
        self.assertFalse(phase_allowed(1,codes_at(1,1000),10.,10.5))
        self.assertFalse(phase_allowed(1,codes_at(1,1000),10.,36.1,raw=True))
        self.assertFalse(phase_allowed(3,codes_at(3,12710),10.,30.))
        self.assertFalse(phase_allowed(3,codes_at(3,12710),10.,35.8,raw=True))

    def test_new_AProof_accepts_timed_preload_rejects_early_or_returned_load(self):
        p = ready();t=p.start+2.01
        row=target(4,t);row['target']=target_at(1,1000)
        p.target(row,t);p.wire(wire(raw_encode(codes_at(1,1000)),t+.001),t+.001)
        self.assertEqual(p.wire_row['codes'],codes_at(1,1000))
        p=ready();t=p.start+.5;row=target(4,t);row['target']=target_at(1,1000)
        with self.assertRaisesRegex(ValueError,'preload phase'):p.target(row,t)
        p=ready();t=p.start+26.1
        with self.assertRaisesRegex(ValueError,'raw tuple'):p.wire(wire(raw_encode(codes_at(1,1000)),t),t)

    def test_A_baseline_witness_must_precede_C_zero_and_be_fresh(self):
        baseline=dict(time=26.0,codes=codes_at(1,13000))
        self.assertEqual(a_zero_witness([baseline],26.002)['A_baseline_time'],26.)
        for rows, at in [([],26.002),([dict(baseline,time=26.003)],26.002),
                         ([baseline],26.021),([dict(baseline,codes=codes_at(1,12991))],26.002)]:
            with self.assertRaises(ValueError):a_zero_witness(rows,at)


if __name__ == '__main__':
    unittest.main()
