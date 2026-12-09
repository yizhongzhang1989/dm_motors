"""Independent rational waveform and fixed-input rejection checks; no I/O."""
import copy
from fractions import Fraction
import unittest
from slow_stroke_envelope import SlowStrokeEnvelope
from slow_stroke_takeup import TakeupStrokeEnvelope, bias_code


class TakeupTests(unittest.TestCase):
    def test_all_samples_against_piecewise_rational_oracle(self):
        for i in range(13001):
            if i <= 500: expected = Fraction(0)
            elif i < 625: expected = Fraction(56*(i-500),125)
            elif i <= 2500: expected = Fraction(56)
            elif i < 2625: expected = Fraction(56*(2625-i),125)
            elif i <= 6500: expected = Fraction(0)
            elif i < 6625: expected = Fraction(56*(i-6500),125)
            else: expected = Fraction(56)
            self.assertEqual(bias_code(i), int(expected+Fraction(1,2)))

    def test_native_tuple_and_frozen_windows(self):
        new, old = TakeupStrokeEnvelope(54442), SlowStrokeEnvelope(54442)
        codes=[]
        for i in range(13001):
            a,b=new.selected(i),old.selected(i)
            self.assertEqual(a[1:],b[1:]);self.assertEqual(a[0]-b[0],bias_code(i));codes.append(a[0])
            if i<=500:self.assertEqual(a,b)
        self.assertLessEqual(max(abs(b-a) for a,b in zip(codes,codes[1:])),2)
        self.assertEqual(max(codes)-54442,423)
        self.assertEqual(min(codes)-54442,-210)
        for lo,hi,bias in [(750,2250,56),(2750,6250,0),(6750,10250,56),(11750,12950,56)]:
            self.assertEqual({bias_code(i) for i in range(lo,hi+1)},{bias})

    def test_plan_rejects_mismatches(self):
        env=TakeupStrokeEnvelope(54442)
        rows=[dict(time=i/500,axis=3,**{k:v for k,v in env.target_at(i).items() if k!='mode'}) for i in range(13001)]
        self.assertFalse(env.validate_plan(rows)['hardware_admission'])
        for key in ['time','axis','position','velocity','kp','kd','torque']:
            bad=copy.deepcopy(rows);bad[6501][key]+=1e-6
            with self.assertRaises(ValueError):env.validate_plan(bad)
        with self.assertRaises(ValueError):env.validate_plan(rows[:-1])

    def test_domain_rejection(self):
        for index in [-1,13001,True,0.0,float('nan')]:
            with self.assertRaises(ValueError):bias_code(index)
        for anchor in [-1,209,65535-422,True,54442.0]:
            with self.assertRaises(ValueError):TakeupStrokeEnvelope(anchor)


if __name__=='__main__':unittest.main()
