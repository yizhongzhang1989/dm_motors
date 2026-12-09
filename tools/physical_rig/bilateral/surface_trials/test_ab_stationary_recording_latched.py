import copy
import unittest

from ab_stationary_recording import qualify_stationary_recording as original
from ab_stationary_recording_latched import (
    qualify_stationary_recording, validate_stationary_ack,
)
from ac_recorder_arm import validate_ack
from test_ab_stationary_recording import Fixture


class TransientFixture(Fixture):
    def stationary(self):
        if self.sent and self.sent[0] + .002 <= self.now < self.sent[0] + .040:
            return False
        return super().stationary()


class LatchedRecordingTests(unittest.TestCase):
    def test_transient_quiet_loss_does_not_age_a_received_history_certificate(self):
        old = TransientFixture()
        with self.assertRaises(ValueError):
            original(old, old.wait, old.stationary, 100.15, old.clock)
        f = TransientFixture()
        ack = qualify_stationary_recording(f, f.wait, f.stationary, 100.15, f.clock)
        self.assertEqual(len(f.sent), 1)
        self.assertGreater(f.clock() - ack['qualified_at'], .02)
        self.assertTrue(validate_stationary_ack(ack, f.clock(), f.stationary))
        # The old instantaneous-age validator itself has not been weakened.
        with self.assertRaises(ValueError):
            validate_ack(ack, ack['request_sent'], f.clock())
        self.assertEqual(ack['axes'], f.rows[0]['axes'])

    def test_stale_gap_missing_and_permanent_motion_still_reject(self):
        for fault in ('stale', 'gap', 'missing', 'moving', 'loses_quiet'):
            with self.subTest(fault=fault):
                f = Fixture(fault)
                with self.assertRaises((ValueError, RuntimeError)):
                    qualify_stationary_recording(f, f.wait, f.stationary, 100.15, f.clock)
                self.assertLessEqual(len(f.sent), 1)

    def test_no_second_request_or_extended_transaction(self):
        f = TransientFixture()
        ack = qualify_stationary_recording(f, f.wait, f.stationary, 100.15, f.clock)
        with self.assertRaisesRegex(ValueError, 'already consumed'):
            qualify_stationary_recording(f, f.wait, f.stationary, 100.15, f.clock)
        with self.assertRaises(ValueError):
            validate_stationary_ack(ack, 100.15, f.stationary)
        altered = copy.deepcopy(ack)
        altered['coordinator_start_deadline'] = ack['request_sent'] + .201
        with self.assertRaises(ValueError):
            validate_stationary_ack(altered, f.clock(), f.stationary)
        self.assertEqual(len(f.sent), 1)

    def test_current_quiet_and_receipt_identity_both_required(self):
        f = Fixture()
        ack = qualify_stationary_recording(f, f.wait, f.stationary, 100.15, f.clock)
        with self.assertRaises(ValueError):
            validate_stationary_ack(ack, f.clock(), lambda: False)
        for change in ({'coordinator_received_at': f.clock() + 1.},
                       {'coordinator_received_at': ack['qualified_at'] + .03},
                       {'whole_recording_continuous': False}):
            bad = copy.deepcopy(ack); bad.update(change)
            with self.assertRaises(ValueError):
                validate_stationary_ack(bad, f.clock(), f.stationary)

    def test_duplicate_or_changed_receipt_rejected_while_waiting(self):
        class Changed(TransientFixture):
            def wait(self, predicate, deadline):
                def checked():
                    if self.rows and self.now > self.sent[0] + .010:
                        self.rows[0]['axes']['1']['count'] -= 1
                    return predicate()
                super().wait(checked, deadline)
        f = Changed()
        with self.assertRaisesRegex(ValueError, 'changed'):
            qualify_stationary_recording(f, f.wait, f.stationary, 100.15, f.clock)

    def test_old_acquisition_rejected_even_with_fresh_receipt_timestamp(self):
        class OldAcquisition(Fixture):
            def wait(self, predicate, deadline):
                def checked():
                    if self.rows:
                        for row in self.rows[0]['axes'].values():
                            row['last_acquired'] = self.now - .021
                    return predicate()
                super().wait(checked, deadline)
        f = OldAcquisition()
        with self.assertRaisesRegex(ValueError, 'acquisition coverage'):
            qualify_stationary_recording(f, f.wait, f.stationary, 100.15, f.clock)

    def test_duplicate_reply_is_never_a_refresh(self):
        class Duplicate(TransientFixture):
            def wait(self, predicate, deadline):
                def checked():
                    if len(self.rows) == 1 and self.now > self.sent[0] + .010:
                        self.rows.append(copy.deepcopy(self.rows[0]))
                    return predicate()
                super().wait(checked, deadline)
        f = Duplicate()
        with self.assertRaisesRegex(ValueError, 'Duplicate'):
            qualify_stationary_recording(f, f.wait, f.stationary, 100.15, f.clock)

    def test_received_history_cannot_disappear_while_waiting_for_quiet(self):
        class Removed(TransientFixture):
            def wait(self, predicate, deadline):
                def checked():
                    if self.rows and self.now > self.sent[0] + .010:
                        self.rows.clear()
                    return predicate()
                super().wait(checked, deadline)
        f = Removed()
        with self.assertRaisesRegex(ValueError, 'disappeared'):
            qualify_stationary_recording(f, f.wait, f.stationary, 100.15, f.clock)


if __name__ == '__main__':
    unittest.main()
