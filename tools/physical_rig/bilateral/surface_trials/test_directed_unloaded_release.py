import unittest

from planned_stop_alias import planned_stop_alias
from unloaded_moving_release import AUDITED_WINDOWS, Observation, Trigger, Witness


class DirectedReleaseTest(unittest.TestCase):
    def packets(self, direction):
        for index in range(51):
            time = 123.4 + index * .002
            progress = min(index, 35) * (25 / 65535) * .2
            for axis in (1, 2, 3):
                yield Observation(axis, index + 1, time, time + .0001 + axis * .00001,
                                  progress * direction * (1 if axis == 3 else -1), True, True)

    def test_both_directions_use_full_100ms_motion_without_last_20ms_code(self):
        for direction in (-1, 1):
            revised = Trigger(100., direction_c=direction, windows=AUDITED_WINDOWS)
            historical = Trigger(100., direction_c=direction)
            for packet in self.packets(direction):
                revised.observe(packet)
                historical.observe(packet)
            self.assertIsNotNone(revised.event)
            self.assertIsNone(historical.event)
            self.assertEqual(set(revised.event['axes']['2']['windows']), {'0.1'})

    def test_independent_witness_rejects_opposite_direction(self):
        detector = Trigger(100., direction_c=-1, windows=AUDITED_WINDOWS)
        wrong = Witness(100., direction_c=1, windows=AUDITED_WINDOWS)
        for packet in self.packets(-1):
            detector.observe(packet)
            wrong.observe(packet, select_event=False)
        with self.assertRaises(ValueError):
            wrong.verify(detector.event, detector.event['host_time'] + .001)

    def test_invalid_direction_or_unapproved_window_rejected(self):
        for direction in (True, 0, 2, float('nan')):
            with self.assertRaises(ValueError):
                Trigger(100., direction_c=direction)
        with self.assertRaises(ValueError):
            Trigger(100., windows=((.02, 0, 1),))


class PlannedStopAliasTest(unittest.TestCase):
    def frame(self, identifier=257):
        return dict(can_id=identifier, received_steady=100010000000,
                    length=8, fd=False, error=False, extended=False, rtr=False,
                    data=[255] * 7 + [253])

    def test_all_nine_extra_stop_routes_only_after_disabled_tail(self):
        for mode in (1, 2, 3):
            for axis in (1, 2, 3):
                frame = self.frame(mode * 256 + axis)
                self.assertTrue(planned_stop_alias(frame, 100.011, started=100., tail_ready=True))
                self.assertFalse(planned_stop_alias(frame, 100.011, started=None, tail_ready=True))
                self.assertFalse(planned_stop_alias(frame, 100.011, started=100., tail_ready=False))

    def test_enable_save_zero_force_and_bad_routes_are_rejected(self):
        for last in (251, 252, 254):
            frame = self.frame()
            frame['data'][-1] = last
            self.assertFalse(planned_stop_alias(frame, 100.011, started=100., tail_ready=True))
        for identifier in (1, 256, 260, 1025):
            self.assertFalse(planned_stop_alias(self.frame(identifier), 100.011,
                                                started=100., tail_ready=True))

    def test_future_and_expired_evidence_is_rejected(self):
        self.assertFalse(planned_stop_alias(self.frame(), 100.009, started=100., tail_ready=True))
        self.assertFalse(planned_stop_alias(self.frame(), 100.251, started=100., tail_ready=True))


if __name__ == '__main__':
    unittest.main()
