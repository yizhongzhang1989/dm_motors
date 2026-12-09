import unittest

import positive_local_hold26 as H
from positive_local_hold_disabled_recovery import pose_from_native
from positive_local_hold_startup_geometry import check as startup_check


class PositiveLocalHoldTests(unittest.TestCase):
    def setUp(self):
        self.positions = {1: 7.98, 2: H.UPPER-.002, 3: 6.18}
        self.ports = {1: '8081', 2: '8082', 3: '8088'}
        self.snapshot = {}
        for axis, port in self.ports.items():
            self.snapshot[port] = {'state': dict(
                position=self.positions[axis], native_position=(4. if axis == 2 else self.positions[axis]),
                absolute_position_valid=True, direction=1, software_offset=0)}

    def row(self, axis, delta=0., status=0, velocity=0., temperature=25):
        native = self.snapshot[self.ports[axis]]['state']['native_position'] + delta
        p = round((native+12.5)/H.POSITION_BIN)
        v = round((velocity+50)*4095/100)
        t = 2047
        d = bytes([(status << 4) | axis, p >> 8, p & 255, v >> 4,
                   ((v & 15) << 4) | (t >> 8), t & 255, temperature, temperature])
        return dict(kind='RX', id=0, length=8, channel=0, fd=False, brs=False,
                    extended=False, rtr=False, error=False, data=d.hex(), ns=1_000_000_000)

    def test_direction_holds_and_native_encoding(self):
        for gap in (-.005, .0006772519631681462, .005):
            g = H.entry(self.positions | {2: H.UPPER-gap})
            self.assertLessEqual(g['nominal_command_speed_max'], .008)
            self.assertGreater(H.TRAVEL, gap+.045+2*H.POSITION_BIN)
            for anchor in (1000, 48000, 64000):
                codes = []
                for i in range(13001):
                    q = H.target_at(i, anchor, gap)
                    code = int((q['position']+12.5)*65535/25)
                    self.assertEqual(code, anchor+round(H.displacement(i/500., gap)/H.POSITION_BIN))
                    self.assertEqual(int(q['kp']*4095/500), 82)
                    self.assertEqual(int(q['kd']*4095/5), 164)
                    self.assertEqual((q['mode'], q['velocity'], q['torque']), (1, 0., 0.))
                    codes.append(code)
                self.assertEqual(max(codes), anchor)
                self.assertEqual(min(codes), anchor+round(-(gap+.045)/H.POSITION_BIN))
                self.assertTrue(all(b-a in (0, -1) for a, b in zip(codes, codes[1:])))
            self.assertEqual(H.displacement(0., gap), 0.)
            self.assertEqual(H.displacement(1., gap), 0.)
            self.assertEqual(H.displacement(9., gap), H.displacement(14., gap))
            self.assertEqual(H.displacement(19., gap), H.displacement(26., gap))

    def test_entry_and_input_rejections(self):
        for gap in (-.005001, .005001, float('nan')):
            with self.assertRaises(ValueError): H.entry(self.positions | {2: H.UPPER-gap})
        for t in (-.001, 26.001, float('inf')):
            with self.assertRaises(ValueError): H.displacement(t, .002)
        for index in (-1, 13001, True, 1.5):
            with self.assertRaises(ValueError): H.target_at(index, 48000, .002)
        with self.assertRaises(ValueError): H.target_at(13000, 0, .002)
        for axis in (1, 3):
            with self.assertRaises(ValueError): H.entry(self.positions | {axis: 12.5-.07})

    def test_real_contact_is_admitted_but_penetration_and_speed_are_bounded(self):
        origin = self.positions[2]
        H.check_sample(2, H.UPPER, origin, .20)
        H.check_sample(2, H.UPPER+.049, origin, -.20)
        for position, velocity in ((H.UPPER+.050001, 0.), (H.UPPER-.029, .201),
                                   (H.UPPER+.01, -.201), (origin, .500001)):
            with self.assertRaises(ValueError): H.check_sample(2, position, origin, velocity)
        for axis in (1, 2, 3):
            lo, hi = H.position_bounds(axis, self.positions[axis])
            for position in (lo-1e-6, hi+1e-6):
                with self.assertRaises(ValueError): H.check_sample(axis, position, self.positions[axis], 0.)

    def test_disabled_and_startup_consumers_preserve_contact_coordinates(self):
        # A/C excursion and B at the actual registered positive face.
        for axis, delta in ((1, .04), (2, .002), (3, -.04)):
            raw = self.row(axis, delta)
            absolute = self.positions[axis]+delta
            a = startup_check(axis, absolute, 1_001_000_000, [raw], self.snapshot)
            b = pose_from_native(self.snapshot, raw, 1_001_000_000, 999_000_000)
            self.assertLessEqual(abs(b['absolute_estimate']-absolute), H.POSITION_BIN)
            self.assertEqual(a['prior_coordinate_offset'], self.positions[axis]-self.snapshot[self.ports[axis]]['state']['native_position'])
        for axis in (1, 2, 3):
            for kw in ({'status': 1}, {'velocity': .52}, {'temperature': 50}):
                raw = self.row(axis, **kw)
                with self.assertRaises(ValueError): pose_from_native(self.snapshot, raw, 1_001_000_000, 999_000_000)
                with self.assertRaises(ValueError): startup_check(axis, self.positions[axis], 1_001_000_000, [raw], self.snapshot)
        with self.assertRaises(ValueError): startup_check(2, self.positions[2]+25, 1_001_000_000, [self.row(2)], self.snapshot)
        with self.assertRaises(ValueError): pose_from_native(self.snapshot, self.row(2), 1_020_000_000, 999_000_000)
        with self.assertRaises(ValueError): pose_from_native(self.snapshot, self.row(2), 1_001_000_000, 1_000_000_001)


if __name__ == '__main__':
    unittest.main()
