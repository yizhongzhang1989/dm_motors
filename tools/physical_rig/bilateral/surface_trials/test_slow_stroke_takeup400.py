"""Independent rational, unchanged-window and rejection checks for 400 ms."""
import copy
from fractions import Fraction
import unittest
from slow_stroke_envelope import SlowStrokeEnvelope
from slow_stroke_takeup import TakeupStrokeEnvelope
from slow_stroke_takeup400 import Takeup400StrokeEnvelope, bias_code


class Takeup400Tests(unittest.TestCase):
    def test_all_samples_against_piecewise_rational_oracle(self):
        for i in range(13001):
            if i <= 500: expected = Fraction(0)
            elif i < 700: expected = Fraction(56*(i-500),200)
            elif i <= 2500: expected = Fraction(56)
            elif i < 2700: expected = Fraction(56*(2700-i),200)
            elif i <= 6500: expected = Fraction(0)
            elif i < 6700: expected = Fraction(56*(i-6500),200)
            else: expected = Fraction(56)
            self.assertEqual(bias_code(i), int(expected+Fraction(1,2)))

    def test_only_ramp_position_changes_and_frozen_windows(self):
        new, old, baseline = Takeup400StrokeEnvelope(54794), TakeupStrokeEnvelope(54794), SlowStrokeEnvelope(54794)
        codes=[]
        for i in range(13001):
            a,b=new.selected(i),old.selected(i)
            self.assertEqual(a[1:],b[1:]);self.assertEqual(a[0]-baseline.selected(i)[0],bias_code(i));codes.append(a[0])
            if not any(lo<i<hi for lo,hi in [(500,700),(2500,2700),(6500,6700)]):self.assertEqual(a,b)
        self.assertLessEqual(max(abs(b-a) for a,b in zip(codes,codes[1:])),2)
        self.assertEqual(max(codes)-54794,423);self.assertEqual(min(codes)-54794,-210)
        for lo,hi,bias in [(750,2250,56),(2750,6250,0),(6750,10250,56),(11750,12950,56)]:
            self.assertEqual({bias_code(i) for i in range(lo,hi+1)},{bias})

    def test_plan_rejects_mismatches(self):
        env=Takeup400StrokeEnvelope(54794)
        rows=[dict(time=i/500,axis=3,**{k:v for k,v in env.target_at(i).items() if k!='mode'}) for i in range(13001)]
        self.assertFalse(env.validate_plan(rows)['hardware_admission'])
        for key in ['time','axis','position','velocity','kp','kd','torque']:
            bad=copy.deepcopy(rows);bad[6501][key]+=1e-6
            with self.assertRaises(ValueError):env.validate_plan(bad)
        with self.assertRaises(ValueError):env.validate_plan(rows[:-1])

    def test_domain_rejection(self):
        for index in [-1,13001,True,0.0,float('nan')]:
            with self.assertRaises(ValueError):bias_code(index)
        for anchor in [-1,209,65535-422,True,54794.0]:
            with self.assertRaises(ValueError):Takeup400StrokeEnvelope(anchor)


if __name__=='__main__':unittest.main()
