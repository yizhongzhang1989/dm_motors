import unittest
import free_long_slow as H


class LongSlow(unittest.TestCase):
    def test_frozen_stroke_and_window(self):
        self.assertAlmostEqual(H.displacement(16.25), -.30)
        self.assertAlmostEqual(H.displacement(25.), -.30)
        self.assertAlmostEqual(H.displacement(26.), -.34375)
        self.assertAlmostEqual((H.displacement(15.)-H.displacement(4.))/11, -.02)
        self.assertAlmostEqual((H.displacement(26.)-H.displacement(25.5))/.5, -.05)

    def test_native_plan_and_directional_bounds(self):
        origin = {1:2.811225, 2:-334.39627, 3:11.356906}
        H.entry(origin)
        anchor = round((origin[3]+12.5)/H.POSITION_BIN)
        last = None
        for i in range(13001):
            target = H.target_at(i,anchor)['position'];H.check_position(3,target,origin[3])
            if last is not None: self.assertLessEqual(target,last)
            last = target
        for a,p in origin.items():
            H.check_position(a,p+(.39 if a != 3 else -.39),p)
            with self.assertRaises(ValueError): H.check_position(a,p+(-.051 if a != 3 else .051),p)
        for b in (H.LOWER+.20,H.UPPER-.55):
            with self.assertRaises(ValueError): H.entry(origin | {2:b})
        with self.assertRaises(ValueError): H.target_at(13000,50)


if __name__ == '__main__': unittest.main()
