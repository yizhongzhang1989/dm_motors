import unittest
import numpy as np
import free_long_slow as old
import free_bidirectional_005 as H
from free_bidirectional_005_metrics import analyze


class Bidirectional005Test(unittest.TestCase):
    def test_analytic_turnpoints_speed_and_wire(self):
        for t,q in [(0,0),(1,0),(7,-.2875),(8,-.2875),(14,0),(15,0),(21,-.2875),(25,-.2875),(26,-.33125)]:
            self.assertAlmostEqual(H.displacement(t),q,places=13)
        times=np.arange(13001)/500
        pos=np.array([H.displacement(float(t)) for t in times])
        self.assertLessEqual(np.max(np.abs(np.diff(pos)/.002)),.05+1e-12)
        self.assertGreaterEqual(float(min(pos)),H.MIN_DISPLACEMENT-1e-12)
        self.assertLessEqual(float(max(pos)),0.)
        for lo,hi,rate in H.MOTION_WINDOWS:
            self.assertAlmostEqual((H.displacement(hi)-H.displacement(lo))/(hi-lo),rate,places=13)
        self.assertAlmostEqual((H.displacement(26)-H.displacement(25.5))/.5,-.05,places=13)
        for i in range(13001):
            t=H.target_at(i,60000);p=int((t['position']+12.5)*65535/25)
            self.assertEqual((int(t['kp']*4095/500),int(t['kd']*4095/5)),(82,1638))
            self.assertEqual((t['mode'],t['velocity'],t['torque']),(1,0.,0.))
            self.assertLessEqual(abs((p-60000)*H.POSITION_BIN-pos[i]),H.POSITION_BIN/2+1e-12)
        self.assertIs(H.position_bounds,old.position_bounds)
        self.assertIs(H.check_position,old.check_position)
        for args in [(-1,60000),(13001,60000),(0,65536),(0.,60000),(True,60000),(13000,0)]:
            with self.assertRaises(ValueError):H.target_at(*args)

    def samples(self, scale=1., B_scale=1.):
        t=np.arange(13001)/500
        a=-scale*np.array([H.displacement(float(x))for x in t])
        return {axis:np.column_stack((t,q,np.zeros_like(t),np.zeros_like(t)))
                for axis,q in [(1,a),(2,B_scale*a),(3,-a)]}

    def test_actual_input_following_and_no_false_empty_pass(self):
        good=analyze(self.samples(),0.)
        for w in good['windows']:
            self.assertTrue(w['B_follows_actual_A']['at_actual_A_speed']['numerically_passed'])
            self.assertGreater(w['B_follows_actual_A']['at_actual_A_speed']['coverage_fraction'],.99)
        for scale in (.4,-1.):
            bad=analyze(self.samples(B_scale=scale),0.)
            self.assertTrue(all(w['B_follows_actual_A']['at_actual_A_speed']['numerically_passed'] is False for w in bad['windows']))
        slow=analyze(self.samples(scale=.5),0.)
        for w in slow['windows']:
            self.assertTrue(w['B_follows_actual_A']['all_resolved_A']['numerically_passed'])
            self.assertIsNone(w['B_follows_actual_A']['at_actual_A_speed']['numerically_passed'])
        zero=analyze(self.samples(scale=0.),0.)
        self.assertTrue(all(w['B_follows_actual_A']['all_resolved_A']['numerically_passed'] is None for w in zero['windows']))
        missing=self.samples();missing[2]=missing[2][missing[2][:,0]<20.]
        with self.assertRaises(ValueError):analyze(missing,0.)


if __name__=='__main__':unittest.main()
