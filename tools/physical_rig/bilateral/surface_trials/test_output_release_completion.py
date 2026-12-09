import struct
import unittest

from output_release_completion import OutputReleaseCompletion


def frame(axis, stamp, query=False, value=1.):
    data = [axis, 0, 0x33, 81] + (list(bytes(4)) if query else list(struct.pack('<f', value)))
    return dict(can_id=0x7ff if query else 0, data=data, length=8,
                received_steady=round(stamp * 1e9), fd=False, error=False,
                extended=False, rtr=False)


def observation(stamp, **changes):
    row = dict(motor_id=1, source_id='AB', bus_epoch=7, state=1, valid=True,
               register_address=81, sensor='output_encoder', output_position=1.,
               rx_steady=round(stamp * 1e9))
    row.update(changes)
    return row


def deliver(collector, axis, stamp, rx_first=False):
    query = frame(axis, stamp-.001, query=True)
    reply = frame(axis, stamp)
    events = [('TX', query), ('RX', reply)]
    for direction, row in reversed(events) if rx_first else events:
        collector.raw(direction, row, stamp+.0001)


class CompletionTests(unittest.TestCase):
    def setUp(self):
        self.c = OutputReleaseCompletion(70., 7, 'AB')
        for axis in (1, 2):
            deliver(self.c, axis, 99.992)
            deliver(self.c, axis, 99.9998)

    def poll(self, now, row=None, **kwargs):
        return self.c.poll(kwargs.pop('endpoint', 100.), kwargs.pop('hard_deadline', 101.), now,
                           a_observation=row, bus_epoch=kwargs.pop('bus_epoch', 7), **kwargs)

    def test_preendpoint_last_sample_does_not_finish(self):
        self.assertIsNone(self.poll(100.002, observation(99.9998)))
        self.assertIsNone(self.c.completed)

    def test_both_axes_and_validated_A_are_required(self):
        deliver(self.c, 1, 100.0078)
        self.assertIsNone(self.poll(100.008, observation(100.0078)))
        deliver(self.c, 2, 100.008)
        self.assertIsNone(self.poll(100.009, observation(99.9998)))
        result = self.poll(100.009, observation(100.0078))
        self.assertEqual(result['performance_end'], 100.)
        self.assertEqual(result['acquisition_deadline'], 100.020)
        self.assertEqual(set(result['brackets']), {1, 2})
        # Successful acquisition remains latched while FINISH is in transit.
        self.assertEqual(self.poll(100.050, observation(100.0078)), result)

    def test_callback_arrival_order_does_not_replace_raw_timestamps(self):
        for axis in (1, 2):
            deliver(self.c, axis, 100.0078, rx_first=True)
        self.assertIsNotNone(self.poll(100.009, observation(100.0078)))

    def test_exact_endpoint_is_accepted(self):
        self.c = OutputReleaseCompletion(70., 7, 'AB')
        for axis in (1, 2):
            deliver(self.c, axis, 99.992)
            deliver(self.c, axis, 100.)
        self.assertIsNotNone(self.poll(100.0001, observation(100.)))

    def test_absent_evidence_expires_and_cannot_resume(self):
        with self.assertRaisesRegex(ValueError, 'missing'):
            self.poll(100.020, observation(99.9998))
        for axis in (1, 2):
            deliver(self.c, axis, 100.021)
        with self.assertRaises(ValueError):
            self.poll(100.022, observation(100.021))
        self.assertIsNone(self.c.completed)

    def test_late_delivery_cannot_erase_deadline(self):
        for axis in (1, 2):
            deliver(self.c, axis, 100.008)
        with self.assertRaisesRegex(ValueError, 'expired'):
            self.poll(100.020001, observation(100.008))

    def test_wrong_identity_sensor_or_unmatched_typed_row_never_completes(self):
        for changes in [dict(motor_id=2), dict(source_id='old'), dict(bus_epoch=8),
                        dict(register_address=80), dict(sensor='rotor'), dict(valid=False),
                        dict(output_position=2.), dict(rx_steady=100009000000)]:
            with self.subTest(changes=changes):
                self.setUp()
                for axis in (1, 2):
                    deliver(self.c, axis, 100.008)
                self.assertIsNone(self.poll(100.009, observation(100.008, **changes)))

    def test_bus_epoch_proof_failure_and_hard_budget_fail(self):
        for changes in [dict(bus_epoch=8), dict(proof_failed=True), dict(hard_deadline=100.019)]:
            with self.subTest(changes=changes):
                self.setUp()
                with self.assertRaises(ValueError):
                    self.poll(99., **changes)

    def test_endpoint_cannot_slide(self):
        self.assertIsNone(self.poll(99.9))
        with self.assertRaisesRegex(ValueError, 'changed'):
            self.poll(100.001, endpoint=100.001)

    def test_orphan_or_ambiguous_reply_cannot_qualify(self):
        deliver(self.c, 1, 100.008)
        self.c.raw('RX', frame(2, 100.008), 100.009)
        self.assertIsNone(self.poll(100.009, observation(100.008)))
        self.c.raw('TX', frame(2, 100.005, query=True), 100.009)
        self.c.raw('TX', frame(2, 100.006, query=True), 100.009)
        self.assertIsNone(self.poll(100.009, observation(100.008)))

    def test_gap_over20ms_and_wrongaxis_are_not_evidence(self):
        self.c = OutputReleaseCompletion(70., 7, 'AB')
        for axis in (1, 2):
            deliver(self.c, axis, 99.980)
            deliver(self.c, axis, 100.008)
        deliver(self.c, 3, 100.009)
        self.assertIsNone(self.poll(100.010, observation(100.008)))

    def test_bad_frame_latches_failure(self):
        for changes in [dict(error=True), dict(received_steady=100100000000),
                        dict(length=7), dict(data=[1, 0, 0x33, 81]+list(struct.pack('<f', float('nan'))))]:
            with self.subTest(changes=changes):
                self.setUp()
                row = frame(1, 100.008)
                row.update(changes)
                with self.assertRaises(ValueError):
                    self.c.raw('RX', row, 100.009)
                with self.assertRaises(ValueError):
                    self.poll(100.010)


if __name__ == '__main__':
    unittest.main()
