import unittest
from collections import deque
from types import SimpleNamespace
from monitor_feedback_reader import FeedbackReader


class FeedbackReaderTest(unittest.TestCase):
    def reader(self, queues):
        delivered, taken = [], []
        class Group:
            busy = False
            blocked = False
            entries = 0
            exits = 0
            def beginning_execution(self, sub):
                if self.blocked:
                    return False
                assert not self.busy
                self.busy = True
                self.entries += 1
                return True
            def ending_execution(self, sub):
                assert self.busy
                self.busy = False
                self.exits += 1
        group = Group()
        subs = [SimpleNamespace(topic_name=t, callback_group=group,
            callback=lambda value,t=t: delivered.append((t,value))) for t in queues]
        node = SimpleNamespace(subscriptions=subs,timers=[],clients=[],services=[])
        class Executor:
            spins = 0
            events = 0
            pending_events = 0
            def _take_subscription(self, sub):
                taken.append(sub.topic_name)
                q = queues[sub.topic_name]
                return q.popleft() if q else None
            def spin_once(self, timeout_sec):
                assert timeout_sec == 0.
                self.spins += 1
                if self.pending_events:
                    self.pending_events -= 1
                    self.events += 1
                    return
                for sub in subs:
                    if not group.beginning_execution(sub):
                        continue
                    try:
                        value = self._take_subscription(sub)
                        if value is not None:
                            sub.callback(value)
                            return
                    finally:
                        group.ending_execution(sub)
            def remove_node(self, value):
                assert value is node
                return 17
            def shutdown(self, **kw):
                return kw
        executor = Executor()
        return FeedbackReader(executor,node,list(queues)),executor,node,group,delivered,taken

    def test_fifo_without_duplicate_delivery_through_both_paths(self):
        r,e,n,g,got,taken = self.reader({'A':deque(range(40)), 'B':deque(range(30))})
        for _ in range(90):
            before = len(got)
            r.spin_once(0.)
            self.assertLessEqual(len(got)-before,1)
        self.assertEqual([x for t,x in got if t=='A'],list(range(40)))
        self.assertEqual([x for t,x in got if t=='B'],list(range(30)))
        self.assertEqual(g.entries,g.exits)

    def test_executor_events_are_serviced_under_continuous_feedback(self):
        r,e,n,g,got,taken = self.reader({'A':deque(range(100))})
        e.pending_events = 5
        for i in range(20):
            r.spin_once(0.)
            self.assertEqual(e.spins,(i+1)//4)
        self.assertEqual(e.events,5)
        self.assertEqual([v for _,v in got],list(range(15)))

    def test_empty_poll_delegates_immediately(self):
        r,e,n,g,got,taken = self.reader({'A':deque()})
        e.pending_events = 3
        for _ in range(3):r.spin_once(0.)
        self.assertEqual(e.events,3)
        self.assertEqual(e.spins,3)

    def test_forced_executor_work_does_not_claim_an_empty_queue(self):
        r,e,n,g,got,taken = self.reader({'A':deque([1,2])})
        r.until_executor = 1
        e.pending_events = 1
        r.spin_once(0.)
        self.assertEqual(e.events,1)
        self.assertEqual(got,[])
        self.assertTrue(r.poll_may_have_work)
        r.spin_once(0.)
        self.assertEqual(got,[('A',1)])
        self.assertFalse(r.poll_may_have_work)

    def test_empty_direct_probe_clears_previous_executor_uncertainty(self):
        r,e,n,g,got,taken = self.reader({'A':deque()})
        r.until_executor = 1
        r.spin_once(0.)
        self.assertTrue(r.poll_may_have_work)
        r.spin_once(0.)
        self.assertFalse(r.poll_may_have_work)
        self.assertEqual(got,[])

    def test_empty_axis_does_not_block_other_axis(self):
        r,e,n,g,got,taken = self.reader({'A':deque(), 'B':deque([1,2,3])})
        for _ in range(3):r.spin_once(0.)
        self.assertEqual(got,[('B',1),('B',2),('B',3)])

    def test_three_source_topics_preserve_all_messages_and_fifo(self):
        expected = {
            '/motor_3/control': list(range(5)),
            '/motor_3/control_result': list(range(127)),
            '/motor_3/target': list(range(131)),
        }
        queues = {topic: deque(values) for topic, values in expected.items()}
        r,e,n,g,got,taken = self.reader(queues)
        e.pending_events = 7
        for _ in range(sum(map(len, expected.values())) + 20):
            before = len(got)
            r.spin_once(0.)
            self.assertLessEqual(len(got) - before, 1)
        for topic, values in expected.items():
            self.assertEqual([value for name, value in got if name == topic], values)
            self.assertFalse(queues[topic])
        self.assertEqual(e.events, 7)
        self.assertEqual(g.entries, g.exits)

    def test_source_node_with_hidden_extra_subscription_is_rejected(self):
        topics = ['/motor_3/control', '/motor_3/control_result', '/motor_3/target']
        r,e,n,g,got,taken = self.reader({topic: deque() for topic in topics})
        n.subscriptions.append(SimpleNamespace(topic_name='/unexpected', callback=lambda _: None))
        with self.assertRaises(ValueError):
            FeedbackReader(e, n, topics)
        self.assertEqual(got, [])

    def test_callback_and_take_errors_release_group_without_retry(self):
        r,e,n,g,got,taken = self.reader({'A':deque([1,2])})
        def fail(value):raise RuntimeError('callback failure')
        n.subscriptions[0].callback = fail
        with self.assertRaisesRegex(RuntimeError,'callback failure'):r.spin_once(0.)
        self.assertEqual(taken,['A'])
        self.assertFalse(g.busy)
        def takefail(sub):raise RuntimeError('take failure')
        e._take_subscription = takefail
        with self.assertRaisesRegex(RuntimeError,'take failure'):r.spin_once(0.)
        self.assertEqual(g.entries,g.exits)

    def test_callback_group_rejection_does_not_take(self):
        r,e,n,g,got,taken = self.reader({'A':deque([1])})
        g.blocked = True
        r.spin_once(0.)
        self.assertEqual(taken,[])
        self.assertEqual(e.spins,1)

    def test_reject_unsupported_nodes_and_waiting(self):
        r,e,n,g,got,taken = self.reader({'A':deque()})
        for topics in ([],['B'],['A','A']):
            with self.assertRaises(ValueError):FeedbackReader(e,n,topics)
        n.timers = [object()]
        with self.assertRaises(ValueError):FeedbackReader(e,n,['A'])
        n.timers = []
        async def asynchronous(value):pass
        n.subscriptions[0].callback = asynchronous
        with self.assertRaises(ValueError):FeedbackReader(e,n,['A'])
        with self.assertRaises(ValueError):r.spin_once(.001)
        self.assertEqual(r.remove_node(n),17)
        self.assertEqual(r.shutdown(timeout_sec=0.),{'timeout_sec':0.})


if __name__ == '__main__':unittest.main()
