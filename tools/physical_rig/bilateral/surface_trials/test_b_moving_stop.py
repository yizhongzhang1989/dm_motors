"""Tests the physical diagnostic boundaries and independent native command encoding."""
import math
import unittest
from b_moving_stop import BIN, LOWER, entry, position_bounds, check_sample, should_stop, MovingStop

class MovingStopTests(unittest.TestCase):
    def test_frozen_pose_and_headroom(self):
        p={1:2.624446153640747,2:-334.5658264160156,3:11.556119913002387}
        result=entry(p)
        self.assertGreater(result['spatial_bounds'][2][0]-LOWER,.10)
        self.assertFalse(result['hardware_admission'])
        for axis in (1,2,3):
            lo,hi=position_bounds(axis,p[axis])
            for q in (lo,hi,lo-BIN,hi+BIN,float('nan')):
                with self.assertRaises(ValueError):check_sample(axis,q,p[axis],0.)
            check_sample(axis,(lo+hi)/2,p[axis],-.49)
            with self.assertRaises(ValueError):check_sample(axis,(lo+hi)/2,p[axis],.5)
    def test_two_independent_trigger_conditions(self):
        self.assertTrue(should_stop(-BIN,-.10))
        self.assertFalse(should_stop(-BIN/2,-.20))
        self.assertFalse(should_stop(-2*BIN,-.09))
        self.assertFalse(should_stop(BIN,-.20))
        for value in (float('nan'),float('inf')):
            with self.assertRaises(ValueError):should_stop(value,-.1)
    def test_timeout_and_stale_input(self):
        m=MovingStop(0.,0.)
        for i in range(170):
            t=i*.002
            self.assertEqual(m.update(t,0.),'hold' if t<.2 else 'drive')
        with self.assertRaisesRegex(RuntimeError,'trigger absent'):m.update(.34,0.)
        m=MovingStop(0.,0.);m.update(0.,0.)
        with self.assertRaises(ValueError):m.update(.021,0.)
    def test_native_drive_is_symmetric_about_bias_compensation(self):
        def quantize(x,low,high,bits):return int((x-low)*((1<<bits)-1)/(high-low))
        velocity_code=quantize(0.,-50.,50.,12)
        v=velocity_code*100/4095-50
        kd_code=quantize(1.,0.,5.,12);kd=kd_code*5/4095
        self.assertEqual((velocity_code,kd_code),(2047,819))
        drives=[]
        for code in (1999,2050,2101):
            target=(code+.5)*20/4095-10
            encoded=quantize(target,-10.,10.,12)
            self.assertEqual(encoded,code)
            drives.append(encoded*20/4095-10+kd*v)
        self.assertAlmostEqual(drives[1],0.,places=12)
        self.assertAlmostEqual(drives[0],-51*20/4095,places=12)
        self.assertAlmostEqual(drives[0],-drives[2],places=12)
if __name__=='__main__':unittest.main()
