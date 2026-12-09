import unittest
import near_contact_exit26 as old
import near_contact_exit_band26 as p

class ExitBandTest(unittest.TestCase):
    def test_same_all_native_targets_and_original_guards(self):
        self.assertIs(p.physical_bounds, old.physical_bounds)
        self.assertIs(p.physical_sample, old.physical_sample)
        for gap in (0., .006, .012237688529239676, .030):
            pose = {1: 5.881723403930664, 2: p.LOWER+gap, 3: 8.302688598632812}
            self.assertFalse(p.entry(pose)['hardware_admission'])
            for i in range(13001):
                self.assertEqual(p.target_at(i, 54532, gap), old.target_at(i, 54532, .005))
            for q, v in ((p.LOWER-.051, 0.), (pose[2]+.401, 0.),
                         (p.LOWER+.020, .201), (pose[2]+.100, .501)):
                with self.assertRaises(ValueError): p.physical_sample(2,q,pose[2],v)
            p.physical_sample(2,pose[2]+.260,pose[2],.020)
        for gap in (-.001,.03001,.15,float('nan')):
            with self.assertRaises(ValueError): p.entry({1:5.88,2:p.LOWER+gap,3:8.30})
        for i in (-1,13001,True,1.):
            with self.assertRaises(ValueError): p.target_at(i,54532,.012)
        with self.assertRaises(ValueError): p.target_at(13000,1,.012)

if __name__=='__main__': unittest.main()
