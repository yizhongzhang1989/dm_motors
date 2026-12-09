import unittest
from types import SimpleNamespace

from fault_disabled_heartbeat import FaultDisabledHeartbeat


class Heartbeat:
    def __init__(self):
        self.closed = False
        self.last_sent_ns = 1_000_000_000
        self.now = 1.006
        self.sent = 0

    def pulse(self):
        self.sent += 1
        self.last_sent_ns = round(self.now * 1e9)
        return True

    def close(self):
        self.closed = True


def proof(now=1.006):
    return SimpleNamespace(fence=1.003, failure=None, sealed_at=None,
        all_matched=lambda: True, raw_fresh_off=lambda now: True,
        final_counts={a: 2 for a in (1, 2, 3)},
        axes={a: dict(fd=1.004, latest_matched=dict(receive_time=now-.001,
            feedback_count=3, target_active=False)) for a in (1, 2, 3)})


class FaultDisabledTests(unittest.TestCase):
    def setUp(self):
        self.h = Heartbeat()
        self.gate = FaultDisabledHeartbeat()
        self.off = proof()

    def tick(self, now=1.006, disabled=True, terminal=1.003, deadline=6.003):
        self.h.now = now
        return self.gate.tick(self.h, self.off, now, terminal=terminal,
                              deadline=deadline, disabled=disabled)

    def test_no_renewal_while_waiting_for_disable(self):
        self.assertFalse(self.tick(disabled=False))
        self.assertEqual(self.h.sent, 0)
        self.assertFalse(self.h.closed)
        self.assertFalse(self.tick(now=1.021, disabled=False))
        self.assertTrue(self.h.closed)

    def test_actual_disabled_then_two_second_observation(self):
        self.assertTrue(self.tick())
        for i in range(1, 402):
            now=1.006+i*.005
            self.off.axes=proof(now).axes
            self.assertTrue(self.tick(now=now))
        self.assertGreater(self.h.sent, 400)

    def test_each_axis_and_raw_evidence_required(self):
        for axis in (1, 2, 3):
            with self.subTest(axis=axis):
                self.setUp()
                self.off.axes[axis]['latest_matched']=None
                self.assertFalse(self.tick())
                self.assertEqual(self.h.sent, 0)
        self.setUp()
        self.off.raw_fresh_off=lambda now: False
        self.assertFalse(self.tick())

    def test_active_or_stale_after_verification_closes_permanently(self):
        for mutation in ('active', 'stale', 'failure'):
            with self.subTest(mutation=mutation):
                self.setUp();self.assertTrue(self.tick())
                if mutation=='active': self.off.axes[2]['latest_matched']['target_active']=True
                elif mutation=='stale': self.off.axes[2]['latest_matched']['receive_time']=.9
                else: self.off.failure='Active TX after matched disabled acquisition'
                self.assertFalse(self.tick(now=1.011))
                self.off=proof(1.012)
                self.assertFalse(self.tick(now=1.012))
                self.assertTrue(self.h.closed)

    def test_blocked_loop_cannot_resume_lease(self):
        self.assertTrue(self.tick())
        self.off=proof(1.027)
        self.assertFalse(self.tick(now=1.027))
        self.assertTrue(self.h.closed)

    def test_deadline_cannot_extend(self):
        self.assertTrue(self.tick(deadline=1.015))
        self.off=proof(1.016)
        self.assertFalse(self.tick(now=1.016, deadline=99.))
        self.assertTrue(self.h.closed)

    def test_sealed_or_changed_fence_cannot_renew(self):
        for mutation in ('sealed', 'fence'):
            with self.subTest(mutation=mutation):
                self.setUp();self.assertTrue(self.tick())
                if mutation=='sealed': self.off.sealed_at=1.007
                else: self.off.fence=1.002
                self.assertFalse(self.tick(now=1.011))
                self.assertTrue(self.h.closed)

    def test_missing_disabled_target_field_is_not_accepted(self):
        self.off.axes[1]['latest_matched']['target_active']=True
        self.assertFalse(self.tick())


if __name__ == '__main__':
    unittest.main()
