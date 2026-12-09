import copy
import unittest
from b_clearance_recovery import BIN, LOWER, entry, completed
from b_clearance_startup_geometry import check
from b_clearance_disabled_recovery import pose_from_native


class ClearanceRecoveryTest(unittest.TestCase):
    def setUp(self):
        self.positions = {1: 2.643139362335205, 2: -334.5653228701557, 3: 11.538183212280273}
        self.snapshot = {p: {'state': dict(position=self.positions[a],
            native_position=(self.positions[a]+12.5) % 25-12.5,
            absolute_position_valid=True, direction=1, software_offset=0)}
            for a, p in ((1, '8081'), (2, '8082'), (3, '8088'))}

    def row(self, axis, q=None, speed=0):
        q = self.positions[axis] if q is None else q
        p = round((((q+12.5) % 25)/25)*65535)
        v = round((speed+50)*4095/100)
        data = bytes([axis, p >> 8, p & 255, v >> 4, ((v & 15) << 4) | 7, 255, 25, 25])
        return dict(kind='RX', id=0, length=8, channel=0, fd=False, brs=False,
                    extended=False, rtr=False, error=False, data=data.hex(), ns=1000000000)

    def consumers(self, axis, q, row=None):
        row = row or self.row(axis, q)
        return (lambda: check(axis, q, 1001000000, [row], self.snapshot),
                lambda: pose_from_native(self.snapshot, row, 1001000000, 999000000))

    def test_current_entry_and_normal_endpoint(self):
        entry(self.positions)
        q = self.positions[2]+.015
        completed(q)
        for axis in self.positions:
            final = q if axis == 2 else self.positions[axis]
            for call in self.consumers(axis, final): call()

    def test_old150mrad_is_not_completed_entry(self):
        with self.assertRaises(ValueError): completed(self.positions[2]+.15)
        # Emergency restoration is allowed inside the separately bounded envelope.
        for call in self.consumers(2, self.positions[2]+.15): call()

    def test_entry_and_completed_corridors_are_distinct(self):
        for clearance in (.099, .12, .145):
            bad = dict(self.positions); bad[2] = LOWER+clearance
            with self.assertRaises(ValueError): entry(bad)
        for clearance in (.12, .145):
            with self.assertRaises(ValueError): completed(LOWER+clearance)

    def test_wrong_turn_backward_and_ac_movement(self):
        for axis, delta in ((2, -.0051), (2, .2001), (1, .0051), (3, -.0051)):
            for call in self.consumers(axis, self.positions[axis]+delta):
                with self.assertRaises(ValueError): call()

    def test_wrong_absolute_turn(self):
        with self.assertRaises(ValueError):
            check(2, self.positions[2]+25, 1001000000, [self.row(2)], self.snapshot)

    def test_coordinate_modification(self):
        for field, value in (('software_offset', .1), ('direction', -1), ('absolute_position_valid', False)):
            s = copy.deepcopy(self.snapshot)
            self.snapshot['8082']['state'][field] = value
            for call in self.consumers(2, self.positions[2]):
                with self.assertRaises(ValueError): call()
            self.snapshot = s

    def test_existing_channel_offset_preserved(self):
        self.snapshot['8082']['state']['native_position'] += .005
        check(2, self.positions[2], 1001000000, [self.row(2, self.positions[2]+.005)], self.snapshot)

    def test_stale_or_pre_stop(self):
        with self.assertRaises(ValueError):
            check(2, self.positions[2], 1020000000, [self.row(2)], self.snapshot)
        for now, stop in ((1020000000, 999000000), (1001000000, 1000000001)):
            with self.assertRaises(ValueError): pose_from_native(self.snapshot, self.row(2), now, stop)

    def test_active_fault_and_temperature(self):
        for code in (0x12, 0xd2):
            row = self.row(2); row['data'] = f'{code:02x}'+row['data'][2:]
            for call in self.consumers(2, self.positions[2], row):
                with self.assertRaises(ValueError): call()
        row = self.row(3); row['data'] = row['data'][:-4]+'3030'
        for call in self.consumers(3, self.positions[3], row):
            with self.assertRaises(ValueError): call()

    def test_bounded_outward_recovery_speed(self):
        # This is recovery geometry; it does not qualify near-contact operation.
        for call in self.consumers(2, self.positions[2]+.015, self.row(2, self.positions[2]+.015, .25)): call()
        for call in self.consumers(2, self.positions[2], self.row(2, speed=.53)):
            with self.assertRaises(ValueError): call()


if __name__ == '__main__': unittest.main()
