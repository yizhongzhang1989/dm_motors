import unittest

import local_contact_reverse as H
import local_contact_hold as G


class ReverseInputTest(unittest.TestCase):
    def test_actual_negative_endpoint_and_finite_holds(self):
        anchor = 63266
        values = [H.target_at(i, anchor) for i in range(13001)]
        codes = [int((v['position']+12.5)/H.POSITION_BIN) for v in values]
        self.assertEqual(set(codes[:501]), {anchor})
        self.assertEqual(set(codes[4500:7501]), {anchor+round(.08/H.POSITION_BIN)})
        self.assertEqual(set(codes[10500:]), {anchor-round(.04/H.POSITION_BIN)})
        self.assertLess(codes[-1], codes[0])
        self.assertLessEqual(max(abs(b-a) for a,b in zip(codes,codes[1:])), 1)
        self.assertTrue(all(b>=a for a,b in zip(codes[:4500],codes[1:4501])))
        self.assertTrue(all(b<=a for a,b in zip(codes[7500:],codes[7501:])))
        self.assertTrue(all(v['kp']==82.5*500/4095 and v['kd']==164.5*5/4095
                            and v['torque']==v['velocity']==0. for v in values))

    def test_target_excursion_does_not_expand_physical_geometry(self):
        q = {1:2.549517869949341, 2:-334.6809997558594, 3:11.634860998252496}
        geometry = H.entry(q)
        self.assertEqual(geometry['spatial_bounds'], G.entry(q)['spatial_bounds'])
        self.assertAlmostEqual(geometry['nominal_command_speed_max'], .0375)
        self.assertEqual(geometry['actual_axis_travel_limit'], .05)
        for axis in q:
            self.assertEqual(H.position_bounds(axis,q[axis]),G.position_bounds(axis,q[axis]))
            with self.assertRaises(ValueError):H.check_position(axis,q[axis]+.08,q[axis])
            H.check_position(axis,q[axis]-.04,q[axis])

    def test_native_bounds_and_finite_index(self):
        for index,anchor in [(13000,0),(4500,65534),(True,63266),(-1,63266),(13001,63266)]:
            with self.assertRaises(ValueError):H.target_at(index,anchor)
        for t in [-.001,26.001,float('nan'),True]:
            with self.assertRaises(ValueError):H.displacement(t)


if __name__=='__main__':unittest.main()
