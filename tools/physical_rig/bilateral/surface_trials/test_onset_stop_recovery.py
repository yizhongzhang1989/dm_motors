import unittest
from onset_stop_recovery import StopRecovery, PERIOD_NS, TIMEOUT_NS


class StopRecoveryTests(unittest.TestCase):
    def test_immediate_confirmation_and_terminal_state(self):
        plan = StopRecovery(1)
        self.assertEqual(plan.poll(1, True), 'done')
        self.assertEqual(plan.retries, 0)
        with self.assertRaises(ValueError): plan.poll(2, True)

    def test_missing_every_frame_is_finite(self):
        plan = StopRecovery(100)
        for n in range(1,20):
            due = 100+n*PERIOD_NS
            self.assertEqual(plan.poll(due-1, False), 'wait')
            self.assertEqual(plan.poll(due, False), 'retry')
        self.assertEqual(plan.retries, 19)
        self.assertEqual(plan.poll(100+TIMEOUT_NS-1, False), 'wait')
        with self.assertRaises(TimeoutError): plan.poll(100+TIMEOUT_NS, False)

    def test_backlog_does_not_cause_retry_burst(self):
        plan = StopRecovery(1)
        delayed = 1+610_000_000
        self.assertEqual(plan.poll(delayed, False), 'retry')
        self.assertEqual(plan.poll(delayed, False), 'wait')
        self.assertEqual(plan.poll(delayed+PERIOD_NS-1, False), 'wait')
        self.assertEqual(plan.poll(delayed+PERIOD_NS, False), 'retry')
        self.assertEqual(plan.poll(delayed+PERIOD_NS+1, True), 'done')
        self.assertEqual(plan.retries, 2)

    def test_invalid_clock_and_late_confirmation(self):
        for bad in (0,-1,True,1.5):
            with self.assertRaises(ValueError): StopRecovery(bad)
        plan = StopRecovery(100)
        with self.assertRaises(ValueError): plan.poll(99, False)
        with self.assertRaises(ValueError): plan.poll(100, 1)
        with self.assertRaises(TimeoutError): plan.poll(100+TIMEOUT_NS, True)


if __name__ == '__main__':
    unittest.main()
