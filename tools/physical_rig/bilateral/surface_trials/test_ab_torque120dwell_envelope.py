import copy
import csv
from pathlib import Path
import unittest
from ab_torque120dwell_envelope import ANCHOR,selected,target_at,wire_allowed,target_allowed,validate_plan


class TorqueEnvelopeTests(unittest.TestCase):
    def test_gain_switch_and_every_selected_code(self):
        for i in range(13001):
            target=target_at(i)
            self.assertTrue(target_allowed(target,ANCHOR))
            self.assertTrue(wire_allowed(selected(i),ANCHOR))
        self.assertEqual(selected(12499),(ANCHOR,2047,328,128,2047))
        self.assertEqual(selected(12500),(ANCHOR,2047,0,205,2047))
        self.assertEqual(selected(12775),(ANCHOR,2047,0,205,2096))
        self.assertEqual(selected(12849),(ANCHOR,2047,0,205,2131))
        self.assertEqual(selected(12925),(ANCHOR,2047,0,205,2167))
        self.assertEqual(selected(13000),(ANCHOR,2047,0,205,2167))

    def test_reject_crossed_modes_unselected_force_and_position(self):
        for codes in ((ANCHOR,2047,328,205,2047),(ANCHOR,2047,0,128,2047),
                      (ANCHOR,2047,328,128,2048),(ANCHOR,2047,0,205,2046),
                      (ANCHOR,2047,0,205,2168),(ANCHOR+1,2047,0,205,2167),
                      (ANCHOR,2048,0,205,2167),(ANCHOR,2047,0,819,2167)):
            self.assertFalse(wire_allowed(codes,ANCHOR))
        self.assertFalse(wire_allowed(selected(13000),ANCHOR+1))
        self.assertFalse(wire_allowed(selected(13000),float(ANCHOR)))
        for changes in (dict(kp=.01),dict(torque=float('nan')),dict(kd=float('inf')),
                        dict(position=target_at(13000)['position']+1e-8),dict(mode=True),dict(velocity=.001)):
            self.assertFalse(target_allowed(dict(target_at(13000),**changes),ANCHOR))

    def test_full_timing_and_transition_mutations_rejected(self):
        root=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session103-ab-torque120dwell-model002')
        baseline=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session101-ac-torque-repeat-model001/C-plan.csv')
        with baseline.open()as f:original=list(csv.DictReader(f))
        with (root/'C-plan.csv').open()as f:rows=list(csv.DictReader(f))
        self.assertEqual(validate_plan(rows,original)['rows'],13001)
        for index,field in ((0,'position'),(1200,'time'),(12499,'kp'),(12500,'kd'),(12576,'torque'),(12775,'torque'),(12850,'torque'),(12999,'velocity')):
            bad=copy.deepcopy(rows);bad[index][field]=str(float(bad[index][field])+.001)
            with self.assertRaises(ValueError):validate_plan(bad,original)
        bad=copy.deepcopy(rows)
        for field in ('kp','kd','torque'):bad[12500][field]=bad[12499][field]
        with self.assertRaises(ValueError):validate_plan(bad,original)
        with self.assertRaises(ValueError):validate_plan(rows[:-1],original)


if __name__=='__main__':unittest.main()
