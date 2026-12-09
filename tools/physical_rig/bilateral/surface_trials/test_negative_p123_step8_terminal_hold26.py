import unittest
import negative_p123_step8_terminal_hold26 as p
import negative_step8_terminal_hold26 as prior


class PositionGainTest(unittest.TestCase):
    def test_identical_displacement_damping_and_finite_endpoint(self):
        for gap in (0., .02374281548236, .30):
            for i in range(13001):
                old = prior.target_at(i, 53558, gap)
                new = p.target_at(i, 53558, gap)
                self.assertEqual({k:v for k,v in new.items()if k!='kp'},
                                 {k:v for k,v in old.items()if k!='kp'})
                self.assertEqual(int(new['kp']*4095/500),123)
            self.assertEqual(p.target_at(13000,53558,gap),p.target_at(7000,53558,gap))
        self.assertEqual(p.C_RELEASE_DIRECTION,1)
        self.assertIs(p.physical_sample,prior.physical_sample)
        self.assertIs(p.physical_bounds,prior.physical_bounds)
        for bad in (-1,13001,True,1.):
            with self.assertRaises(ValueError):p.target_at(bad,53558,.024)


if __name__=='__main__':unittest.main()
