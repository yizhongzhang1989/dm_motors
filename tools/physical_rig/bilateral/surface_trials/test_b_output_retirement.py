import copy
import unittest

from b_output_retirement import cancelled_after_stop


class RetirementTests(unittest.TestCase):
    def setUp(self):
        self.identity = dict(direction=1., software_offset=0., pmax=12.5, vmax=50., tmax=10.)
        self.previous = dict(observation_id=150, observation_epoch=1)
        self.row = dict(state=3, valid=False, motor_id=2, register_address=81,
                        sensor='output_encoder', source_id='b', bus_epoch=7,
                        profile='j4310_v12', task_id=0, session_locked=False,
                        device_sample_time_known=False, direction=1., software_offset=0.,
                        mapping_p=12.5, mapping_v=50., mapping_t=10.,
                        message='neutral output retired position observation; retired 81 confirmed by observed TX then RX',
                        requested_steady=999_000_000, tx_steady=999_500_000,
                        rx_steady=1_001_000_000, completed_steady=1_002_000_000,
                        observation_id=151, observation_epoch=1)

    def check(self, row=None, fence=1., now=1.004):
        return cancelled_after_stop(self.row if row is None else row, 'b', self.identity,
                                    7, fence, now, self.previous)

    def test_inflight_read_retired_after_stop_is_notification(self):
        original = copy.deepcopy(self.row)
        self.assertTrue(self.check())
        self.assertEqual(self.row, original)
        self.row['message'] = 'STOP retired native observation'
        self.row['tx_steady'] = self.row['rx_steady'] = 0
        self.assertTrue(self.check())

    def test_other_observation_states_are_not_cancel_notifications(self):
        for state, valid in ((1, True), (2, False), (4, False), (3, True)):
            row = dict(self.row, state=state, valid=valid)
            self.assertFalse(self.check(row))

    def test_pre_stop_stale_and_future_notifications_are_rejected(self):
        for fence, now in ((None, 1.004), (1.003, 1.004), (1., 1.001), (1., 1.023)):
            with self.subTest(fence=fence, now=now), self.assertRaises(ValueError):
                self.check(fence=fence, now=now)

    def test_identity_chronology_and_replays_fail(self):
        for key, value in (('motor_id', 1), ('register_address', 80), ('source_id', 'other'),
                           ('bus_epoch', 8), ('mapping_p', 25.), ('task_id', 1),
                           ('session_locked', True), ('device_sample_time_known', True),
                           ('message', 'unknown retirement'), ('observation_id', 150),
                           ('observation_epoch', 2), ('requested_steady', 0),
                           ('tx_steady', 998_000_000), ('rx_steady', 998_000_000),
                           ('completed_steady', 999_000_000)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.check(dict(self.row, **{key: value}))


if __name__ == '__main__':
    unittest.main()
