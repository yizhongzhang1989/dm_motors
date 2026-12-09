import unittest
from physical_heartbeat_gate import proof


class HeartbeatGateTests(unittest.TestCase):
    def setUp(self):
        self.now = 1_000_000_000
        self.status = [1, 123, self.now-500_000, 1, 0, 1, 0, 0,
                       37, self.now-1_000_000, 50, self.now-2_000_000]
        self.trace = [(37, self.now-1_000_000, 0, 0, 0, 0)]

    def check(self):
        return proof(self.status, self.now, 123, self.trace, 49)

    def test_both_accepted_before_enable(self):
        self.assertTrue(self.check()['owner_trace_joined'])

    def test_no_status(self):
        self.assertIsNone(proof(None, self.now, 123, self.trace, 49))

    def test_missing_peer_or_not_ready(self):
        for index in (5, 8, 10):
            with self.subTest(index=index):
                old=self.status[index];self.status[index]=0
                self.assertIsNone(self.check());self.status[index]=old

    def test_stale_status_and_each_peer(self):
        for index in (2, 9, 11):
            with self.subTest(index=index):
                old=self.status[index];self.status[index]=self.now-20_000_000
                self.assertIsNone(self.check());self.status[index]=old

    def test_epoch_rejected(self):
        self.status[1]=124
        with self.assertRaisesRegex(ValueError, 'epoch'):
            self.check()

    def test_active_latched_or_prior_started_rejected(self):
        for index in (4, 6, 7):
            with self.subTest(index=index):
                self.status[index]=1
                with self.assertRaises(ValueError):
                    self.check()
                self.status[index]=0

    def test_nonlocal_owner_trace_rejected(self):
        self.trace=[]
        with self.assertRaisesRegex(ValueError, 'publication trace'):
            self.check()

    def test_monitor_must_cover_independent_arm_receipt(self):
        self.status[10]=48
        self.assertIsNone(self.check())

    def test_future_peer_timestamp_rejected(self):
        self.status[11]=self.now+1
        self.assertIsNone(self.check())


if __name__ == '__main__':
    unittest.main()
