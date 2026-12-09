import unittest
from ac_balanced_command_audit import expected_sample


class ExactSampleTests(unittest.TestCase):
    def setUp(self):
        self.plan = [dict(position=0., velocity=0., kp=0., kd=.5, torque=x)
                     for x in (0., .1, -.1, 0.)]
        self.times = [0., .002, .004, .006]

    def row(self, index, elapsed, phase='plan'):
        return dict(self.plan[index], mode=1, phase=phase, sample_elapsed=elapsed)

    def test_exact_zero_order_hold(self):
        for i in range(3):
            for offset in (0., .00001, .00199):
                self.assertEqual(expected_sample(self.plan,self.times,self.row(i,self.times[i]+offset)),i)
        self.assertEqual(expected_sample(self.plan,self.times,self.row(0,0.,'arming')),0)

    def test_wrong_sample_sign_amplitude_and_premature_force(self):
        for r in [self.row(1,.001),self.row(1,.004),self.row(2,.002),self.row(1,0.,'arming'),
                  self.row(0,.006),self.row(0,-.001),self.row(0,.001,'probe'),
                  dict(self.row(1,.002),torque=.100001),dict(self.row(0,0.),phase='neutral')]:
            with self.assertRaises(ValueError):expected_sample(self.plan,self.times,r)


if __name__ == '__main__':
    unittest.main()
