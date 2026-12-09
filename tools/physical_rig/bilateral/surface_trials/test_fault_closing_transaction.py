"""Closing rejection must never partially commit a finite off proof."""
import unittest

from bilateral_lease_retirement import LeaseRetirement


class OffEvidence:
    def __init__(self):
        self.sealed_at = None
        self.attempts = 0

    def seal(self, now, fresh):
        self.attempts += 1
        if not fresh:
            raise ValueError('stale independent evidence')
        self.sealed_at = now


class ClosingTransactionTests(unittest.TestCase):
    def setUp(self):
        self.retirement = LeaseRetirement(91, {a: {'master_id': 0} for a in (1, 2, 3)})
        self.off = OffEvidence()
        self.status = dict(epoch=91, ready=False, endpoint_ready=False,
                           error='Emergency STOP latched: operator request; broker restart required')

    def test_failed_stop_never_seals_and_cannot_be_retried_with_cleaner_status(self):
        bad = dict(self.status, error=self.status['error'] +
                   '; STOP transmission failed: serial write timed out after 0/30 bytes; bus latched')
        for status in (bad, self.status):
            with self.assertRaises(ValueError):
                self.retirement.begin_after_off_proof(12., self.off, True, status)
        self.assertEqual(self.off.attempts, 0)
        self.assertIsNone(self.off.sealed_at)
        self.assertIsNone(self.retirement.started)
        self.assertFalse(self.retirement.report()['success'])

    def test_stale_off_proof_prevents_retirement_commit(self):
        with self.assertRaisesRegex(ValueError, 'stale independent evidence'):
            self.retirement.begin_after_off_proof(12., self.off, False, self.status)
        self.assertIsNone(self.off.sealed_at)
        self.assertIsNone(self.retirement.started)
        self.assertIsNotNone(self.retirement.failure)

    def test_valid_closing_still_requires_new_raw_stop_and_feedback(self):
        self.retirement.begin_after_off_proof(12., self.off, True, self.status)
        self.assertEqual(self.off.sealed_at, 12.)
        self.assertEqual(self.retirement.started, 12.)
        self.assertFalse(self.retirement.tick(12.01))
        self.assertFalse(self.retirement.tick(12.25))
        self.assertIn('Missing broker latch/ABC raw disable', self.retirement.failure)


if __name__ == '__main__':
    unittest.main()
