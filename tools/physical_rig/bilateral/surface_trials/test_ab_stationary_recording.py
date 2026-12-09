import unittest

from ab_recording_barrier import qualify_recording
from ab_stationary_recording import qualify_stationary_recording
from ac_recorder_arm import validate_ack


class Fixture:
    def __init__(self, fault=None, quiet_delay=.0282):
        self.now = 100.
        self.quiet_at = self.now + quiet_delay
        self.fault = fault
        self.rows = []
        self.sent = []

    def clock(self):
        return self.now

    def send(self, line):
        self.sent.append(float(line.split()[1]))

    def stationary(self):
        if self.fault == 'moving':
            return False
        if self.fault == 'loses_quiet' and self.sent:
            return self.now < self.sent[0] + .002
        return self.now >= self.quiet_at

    def wait(self, predicate, deadline):
        while not predicate():
            if self.now >= deadline:
                raise RuntimeError('Original startup deadline')
            self.now += .0005
            if self.sent and not self.rows and self.now >= self.sent[0] + .0033:
                if self.fault == 'missing':
                    continue
                at = self.now - (.03 if self.fault == 'stale' else 0)
                ack = dict(type='ARM_RECORDING_QUALIFIED', request_sent=self.sent[0],
                           qualified_at=at, whole_recording_continuous=True,
                           axes={str(a): dict(first_count=100, last_count=250,
                               count=151, first_acquired=self.sent[0]-.3,
                               last_acquired=at) for a in (1, 2, 3)})
                if self.fault == 'gap':
                    ack['axes']['2']['count'] = 150
                self.rows.append(ack)


class StationaryRecordingTests(unittest.TestCase):
    def test_old_order_expires_after_quiet_wait(self):
        f = Fixture()
        ack = qualify_recording(f, f.wait, f.clock)
        f.wait(f.stationary, 100.15)
        with self.assertRaisesRegex(ValueError, 'expired'):
            validate_ack(ack, ack['request_sent'], f.clock())

    def test_quiet_precedes_one_fresh_qualification(self):
        f = Fixture()
        ack = qualify_stationary_recording(f, f.wait, f.stationary, 100.15, f.clock)
        self.assertEqual(len(f.sent), 1)
        self.assertGreaterEqual(f.sent[0], f.quiet_at)
        self.assertTrue(validate_ack(ack, ack['request_sent'], f.clock()))

    def test_moving_never_requests_qualification(self):
        f = Fixture('moving')
        with self.assertRaises(RuntimeError):
            qualify_stationary_recording(f, f.wait, f.stationary, 100.05, f.clock)
        self.assertEqual(f.sent, [])

    def test_lost_quiet_stale_gap_and_missing_receipt_reject(self):
        for fault in ('loses_quiet', 'stale', 'gap', 'missing'):
            with self.subTest(fault=fault):
                f = Fixture(fault)
                with self.assertRaises((ValueError, RuntimeError)):
                    qualify_stationary_recording(f, f.wait, f.stationary, 100.15, f.clock)
                self.assertEqual(len(f.sent), 1)

    def test_no_refresh_or_second_request(self):
        f = Fixture()
        qualify_stationary_recording(f, f.wait, f.stationary, 100.15, f.clock)
        with self.assertRaisesRegex(ValueError, 'already consumed'):
            qualify_stationary_recording(f, f.wait, f.stationary, 100.15, f.clock)
        self.assertEqual(len(f.sent), 1)

    def test_original_deadline_and_final_age_still_apply(self):
        f = Fixture()
        with self.assertRaises(RuntimeError):
            qualify_stationary_recording(f, f.wait, f.stationary, 100.02, f.clock)
        self.assertEqual(f.sent, [])
        f = Fixture()
        ack = qualify_stationary_recording(f, f.wait, f.stationary, 100.15, f.clock)
        f.now += .025
        with self.assertRaisesRegex(ValueError, 'expired'):
            validate_ack(ack, ack['request_sent'], f.clock())


if __name__ == '__main__':
    unittest.main()
