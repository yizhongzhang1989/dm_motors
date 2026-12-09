import copy
import unittest

from contact_entry_startup_geometry import check, BIN


class StartupGeometryTest(unittest.TestCase):
    def setUp(self):
        self.snapshot = {}
        self.positions = {1: 2.774827003479004, 2: -334.4613342285156, 3: 11.406364440917969}
        for axis, port in ((1, '8081'), (2, '8082'), (3, '8088')):
            q = self.positions[axis]
            self.snapshot[port] = {'state': dict(position=q,
                native_position=(q+12.5) % 25-12.5,
                absolute_position_valid=True, direction=1, software_offset=0)}

    def row(self, axis, q=None):
        q = self.positions[axis] if q is None else q
        p = round((((q+12.5) % 25)/25)*65535)
        b = bytes([axis, p >> 8, p & 255, 0x7f, 0xf7, 0xff, 25, 25])
        return dict(kind='RX', id=0, length=8, channel=0, fd=False,
                    brs=False, extended=False, rtr=False, error=False,
                    data=b.hex(), ns=1000000000)

    def test_all_axes_and_preserved_multiturn(self):
        for axis in self.positions:
            r = check(axis, self.positions[axis], 1001000000,
                      [self.row(axis)], self.snapshot)
            self.assertEqual(r['absolute80'], self.positions[axis])

    def test_displaced_disabled_endpoints_in_both_consumers(self):
        from bilateral_contact_entry_disabled_recovery import pose_from_native
        for axis in self.positions:
            q = self.positions[axis]+(-.24 if axis != 3 else .24)
            row = self.row(axis, q)
            check(axis, q, 1001000000, [row], self.snapshot)
            result = pose_from_native(self.snapshot, row, 1001000000, 999000000)
            self.assertAlmostEqual(result['absolute_estimate'], q, delta=BIN)
        for axis in self.positions:
            q = self.positions[axis]+(.051 if axis != 3 else -.051)
            row = self.row(axis, q)
            with self.assertRaises(ValueError): check(axis, q, 1001000000, [row], self.snapshot)
            with self.assertRaises(ValueError): pose_from_native(self.snapshot, row, 1001000000, 999000000)
        with self.assertRaises(ValueError): pose_from_native(self.snapshot, self.row(1), 1001000000, 1000000001)

    def test_wrong_absolute_turn_rejected(self):
        with self.assertRaises(ValueError):
            check(2, self.positions[2]+25, 1001000000,
                  [self.row(2)], self.snapshot)

    def test_estimate_bias_does_not_become_precision_requirement(self):
        s = copy.deepcopy(self.snapshot)
        s['8081']['state']['position'] += 1.3*BIN
        check(1, self.positions[1], 1001000000, [self.row(1)], s)

    def test_existing_channel_offset_is_preserved(self):
        self.snapshot['8082']['state']['native_position'] += .005
        check(2, self.positions[2], 1001000000,
              [self.row(2, self.positions[2]+.005)], self.snapshot)

    def test_inconsistent_native_rejected_within_travel_envelope(self):
        with self.assertRaises(ValueError):
            check(1, self.positions[1]+.02, 1001000000,
                  [self.row(1)], self.snapshot)

    def test_stale_native_rejected(self):
        with self.assertRaises(ValueError):
            check(1, self.positions[1], 1020000000,
                  [self.row(1)], self.snapshot)

    def test_active_or_wrong_axis_rejected(self):
        bad = self.row(1); bad['data'] = '11'+bad['data'][2:]
        for row in (bad, self.row(2)):
            with self.assertRaises(ValueError):
                check(1, self.positions[1], 1001000000, [row], self.snapshot)

    def test_native_travel_rejected(self):
        with self.assertRaises(ValueError):
            check(1, self.positions[1]-.301, 1001000000,
                  [self.row(1, self.positions[1]-.301)], self.snapshot)

    def test_nonfinite_or_modified_coordinate_rejected(self):
        for q in (float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                check(1, q, 1001000000, [self.row(1)], self.snapshot)
        self.snapshot['8081']['state']['software_offset'] = .1
        with self.assertRaises(ValueError):
            check(1, self.positions[1], 1001000000,
                  [self.row(1)], self.snapshot)

    def test_near_surface_speed_and_clearance_in_both_consumers(self):
        from approach_lower46 import LOWER
        from bilateral_contact_entry_disabled_recovery import pose_from_native
        for clearance, speed, accepted in ((.060, .19, True),
                                           (.060, .22, False),
                                           (.160, .22, True),
                                           (-.051, 0., False)):
            q = LOWER + clearance
            row = self.row(2, q)
            data = bytearray.fromhex(row['data'])
            v = round((speed+50)*4095/100)
            data[3], data[4] = v >> 4, ((v & 15) << 4) | (data[4] & 15)
            row['data'] = data.hex()
            for call in (lambda: check(2, q, 1001000000, [row], self.snapshot),
                         lambda: pose_from_native(self.snapshot, row, 1001000000, 999000000)):
                if accepted:
                    call()
                else:
                    with self.assertRaises(ValueError): call()


if __name__ == '__main__':
    unittest.main()
