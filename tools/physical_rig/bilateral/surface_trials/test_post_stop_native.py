"""Causal admission and unknown-outcome cases for the read-only sidecar."""
import unittest
from post_stop_native import Gate, TRANSIENT


class GateTest(unittest.TestCase):
    def prepared(self):
        g = Gate()
        g.fc, g.active, g.fd, g.off_rx = 1, 2, 1_000_000, 2_000_000
        return g

    def test_idle_without_episode_never_arms(self):
        g = Gate()
        self.assertFalse(g.eligible(3_000_000,True))
        g.fd,g.off_rx = 1_000_000,2_000_000
        self.assertFalse(g.eligible(3_000_000,True))

    def test_needs_post_fd_compact_and_idle_state(self):
        g = self.prepared()
        self.assertFalse(g.eligible(3_000_000,False))
        g.off_rx = 999_999
        self.assertFalse(g.eligible(3_000_000,True))
        g.off_rx = 2_000_000
        self.assertTrue(g.eligible(3_000_000,True))

    def test_unknown_outcome_never_retried(self):
        g = self.prepared();g.sent(1,3_000_000)
        self.assertFalse(g.eligible(10_000_000,True))
        with self.assertRaisesRegex(RuntimeError,'unknown outcome'):
            g.tick(23_000_000)

    def test_acceptance_never_renewed(self):
        g = self.prepared();g.sent(1,3_000_000);g.reply(1,4_000_000,True,'ok')
        self.assertFalse(g.eligible(8_000_000,True))
        self.assertFalse(g.eligible(3_000_000_000,True))
        with self.assertRaises(RuntimeError):g.reply(1,5_000_000,True,'ok')

    def test_only_negative_transient_can_retry(self):
        g = self.prepared();g.sent(1,3_000_000);g.reply(1,4_000_000,False,TRANSIENT)
        self.assertFalse(g.eligible(5_999_999,True))
        self.assertTrue(g.eligible(6_000_000,True))
        g.sent(2,6_000_000)
        with self.assertRaisesRegex(RuntimeError,'rejected'):g.reply(2,7_000_000,False,'replay')

    def test_fixed_deadline_does_not_follow_rejections(self):
        g = self.prepared();g.sent(1,30_000_000);g.reply(1,35_000_000,False,TRANSIENT)
        with self.assertRaisesRegex(RuntimeError,'fixed40ms'):g.tick(41_000_000)

    def test_late_or_wrong_reply_does_not_authorize_retry(self):
        for request_id, now in [(2,4_000_000),(1,23_000_000)]:
            with self.subTest(request_id=request_id,now=now):
                g=self.prepared();g.sent(1,3_000_000)
                with self.assertRaises(RuntimeError):g.reply(request_id,now,False,TRANSIENT)
                self.assertIsNotNone(g.pending)


if __name__ == '__main__':
    unittest.main()
