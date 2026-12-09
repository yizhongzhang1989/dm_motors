"""Regression tests for two-axis starvation and bounded, interruptible dispatch."""
import unittest
from collections import deque

from native_pair_reader import NativePairReader
import test_monitor_feedback_reader as feedback_fixture


class NativePairReaderTest(unittest.TestCase):
    def fixture(self, queues=None):
        return feedback_fixture.FeedbackReaderTest().reader(queues or {'A': deque([1]), 'C': deque([2])})

    def test_costly_first_callback_cannot_starve_second_axis(self):
        r, e, n, g, got, taken = self.fixture()
        r.next_index = 1
        clock = [0.]
        for sub in r.subscriptions:
            callback = sub.callback
            def costly(value, callback=callback):
                clock[0] += .000558020
                callback(value)
            sub.callback = costly
        NativePairReader(r).spin_pair(lambda: False)
        self.assertEqual(got, [('C', 2), ('A', 1)])
        self.assertGreater(clock[0], .0004)
        self.assertEqual(g.entries, g.exits)

    def test_fifo_and_bounded_service_under_backlog(self):
        r, e, n, g, got, taken = self.fixture({'A': deque(range(100)), 'C': deque(range(100))})
        pair = NativePairReader(r)
        for i in range(110):
            before = len(got)
            pair.spin_pair(lambda: False)
            self.assertLessEqual(len(got)-before, 3 if (i+1)%4 == 0 else 2)
        self.assertEqual([v for a, v in got if a == 'A'], list(range(100)))
        self.assertEqual([v for a, v in got if a == 'C'], list(range(100)))
        self.assertEqual(e.spins, 27)
        self.assertEqual(g.entries, g.exits)

    def test_stop_between_axes_prevents_second_callback(self):
        r, e, n, g, got, taken = self.fixture()
        NativePairReader(r).spin_pair(lambda: bool(got))
        self.assertEqual(got, [('A', 1)])
        self.assertEqual(e.spins, 0)
        self.assertEqual(g.entries, g.exits)

    def test_callback_exception_releases_group_and_propagates(self):
        r, e, n, g, got, taken = self.fixture()
        def fail(value):
            raise RuntimeError('guard failed')
        r.subscriptions[0].callback = fail
        with self.assertRaisesRegex(RuntimeError, 'guard failed'):
            NativePairReader(r).spin_pair(lambda: False)
        self.assertEqual(taken, ['A'])
        self.assertFalse(g.busy)
        self.assertEqual(g.entries, g.exits)

    def test_busy_group_and_empty_lane_never_fabricate_delivery(self):
        r, e, n, g, got, taken = self.fixture({'A': deque(), 'C': deque([2])})
        pair = NativePairReader(r)
        g.blocked = True
        self.assertEqual(pair.spin_pair(lambda: False), 0)
        g.blocked = False
        self.assertEqual(pair.spin_pair(lambda: False), 1)
        self.assertEqual(got, [('C', 2)])

    def test_alternates_first_axis_and_preserves_lifecycle(self):
        r, e, n, g, got, taken = self.fixture({'A': deque(range(4)), 'C': deque(range(4))})
        pair = NativePairReader(r)
        pair.spin_pair(lambda: False)
        pair.spin_pair(lambda: False)
        self.assertEqual(taken, ['A', 'C', 'C', 'A'])
        self.assertEqual(pair.remove_node(n), 17)
        self.assertEqual(pair.shutdown(timeout_sec=0.), {'timeout_sec': 0.})

    def test_requires_exact_pair(self):
        r, *_ = self.fixture({'A': deque([1])})
        with self.assertRaises(ValueError):
            NativePairReader(r)


if __name__ == '__main__':
    unittest.main()
