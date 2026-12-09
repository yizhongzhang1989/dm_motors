import copy
import csv
from pathlib import Path
import unittest
from ac_return_loading_envelope import ANCHOR,validate_plan,wire_allowed,target_allowed


class ReverseEnvelopeTests(unittest.TestCase):
    def test_exact_native_bounds_and_wrong_tuple(self):
        for position in (ANCHOR-419,ANCHOR):
            for torque in (2047-61,2047,2047+61):
                self.assertTrue(wire_allowed((position,2047,328,128,torque),ANCHOR))
        for codes in ((ANCHOR+1,2047,328,128,2047),(ANCHOR-420,2047,328,128,2047),
                      (ANCHOR,2047,164,164,2047),(ANCHOR,2048,328,128,2047),
                      (ANCHOR,2047,328,128,2109)):
            self.assertFalse(wire_allowed(codes,ANCHOR))
        self.assertFalse(wire_allowed((ANCHOR,2047,328,128,2047),ANCHOR+1))

    def test_entire_selected_plan(self):
        root=Path(__file__).parent
        baseline=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session90-ac-local-damping-model001/C-plan.csv')
        with baseline.open()as f:original=list(csv.DictReader(f))
        with (root/'C-plan.csv').open()as f:rows=list(csv.DictReader(f))
        self.assertEqual(validate_plan(rows,original)['rows'],13001)
        for field in ('time','position','velocity','kp','kd','torque'):
            bad=copy.deepcopy(rows);bad[1200][field]=str(float(bad[1200][field])+.001)
            with self.assertRaises(ValueError):validate_plan(bad,original)
        with self.assertRaises(ValueError):validate_plan(rows[:-1],original)

    def test_target_nonfinite_or_forward_excursion_rejected(self):
        target=dict(mode=1,position=(ANCHOR+.5)*25/65535-12.5,velocity=0.,
                    kp=328.5*500/4095,kd=128.5*5/4095,torque=0.)
        self.assertTrue(target_allowed(target,ANCHOR))
        for changed in (dict(position=target['position']+25/65535),dict(kd=float('nan')),
                        dict(velocity=.01),dict(kp=164.5*500/4095)):
            self.assertFalse(target_allowed(dict(target,**changed),ANCHOR))


if __name__=='__main__':unittest.main()
