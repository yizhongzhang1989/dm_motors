import unittest
import negative_stepped_terminal_hold26 as p
import negative_stepped_entry30_cycle26 as old

class SteppedTerminalTest(unittest.TestCase):
    def test_executed_loading_prefix_and_constant_terminal_target(self):
        for gap in (.15, .21264662407611468, .30):
            for i in range(9001):
                self.assertEqual(p.target_at(i, 53950, gap), old.target_at(i, 53950, gap))
            held=p.target_at(7000,53950,gap)
            for i in range(7000,13001):
                self.assertEqual(p.target_at(i,53950,gap), held)
            self.assertAlmostEqual(p.displacement(26.,gap),gap+.058)
            self.assertEqual(p.C_RELEASE_DIRECTION,1)
            self.assertEqual(p.MOTION_WINDOWS,())
            self.assertLess(p.displacement(26.,gap)+p.POSITION_BIN,p.LOCAL_TRAVEL)
        for bad in (-1,13001,True,1.):
            with self.assertRaises(ValueError):p.target_at(bad,53950,.212)
        for bad in (-.001,26.001,float('nan')):
            with self.assertRaises(ValueError):p.displacement(bad,.212)

    def test_original_geometry_guards_remain(self):
        self.assertIs(p.physical_sample,old.physical_sample)
        self.assertIs(p.physical_bounds,old.physical_bounds)
        pose={1:6.085022449493408,2:p.LOWER+.21265,3:8.080406188964844}
        self.assertFalse(p.entry(pose)['hardware_admission'])
        for gap in (.012,.149,.301,float('nan')):
            with self.assertRaises(ValueError):p.entry({**pose,2:p.LOWER+gap})
        for q,v in ((p.LOWER-.051,0.),(pose[2]+.401,0.),(p.LOWER+.01,.201),(pose[2],.501)):
            with self.assertRaises(ValueError):p.physical_sample(2,q,pose[2],v)

if __name__=='__main__':unittest.main()
