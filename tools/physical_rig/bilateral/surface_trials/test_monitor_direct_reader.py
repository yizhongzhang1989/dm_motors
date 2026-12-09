import unittest
from types import SimpleNamespace
from collections import deque
from monitor_direct_reader import DirectReader


class DirectTest(unittest.TestCase):
    def setup_reader(self, queues):
        observed=[];takes=[]
        subs=[SimpleNamespace(topic_name=t,callback=lambda msg,t=t:observed.append((t,msg)))for t in queues]
        node=SimpleNamespace(subscriptions=subs,timers=[],clients=[],services=[])
        class Executor:
            def _take_subscription(self,sub):
                takes.append(sub.topic_name);q=queues[sub.topic_name]
                return q.popleft()if q else None
            def remove_node(self,n):self.removed=n;return 17
            def shutdown(self,**kw):self.shutdown_kw=kw;return True
        executor=Executor();reader=DirectReader(executor,node,list(queues))
        return reader,node,executor,observed,takes

    def test_fifo_fairness_and_one_callback_per_poll(self):
        r,n,e,got,takes=self.setup_reader({'A':deque([1,2,3]),'B':deque([4,5])})
        for _ in range(5):r.spin_once(0.)
        self.assertEqual(got,[('A',1),('B',4),('A',2),('B',5),('A',3)])
        r.spin_once(0.);self.assertEqual(takes[-2:],['B','A'])

    def test_idle_does_not_starve_other_reader(self):
        r,n,e,got,takes=self.setup_reader({'A':deque([]),'B':deque([4,5])})
        r.spin_once(0.);r.spin_once(0.)
        self.assertEqual(got,[('B',4),('B',5)])

    def test_take_and_callback_errors_propagate_without_retry(self):
        r,n,e,got,takes=self.setup_reader({'A':deque([1,2])})
        def fail(msg):raise RuntimeError('callback')
        n.subscriptions[0].callback=fail
        with self.assertRaisesRegex(RuntimeError,'callback'):r.spin_once(0.)
        self.assertEqual(len(takes),1)
        def takefail(sub):raise RuntimeError('take')
        e._take_subscription=takefail
        with self.assertRaisesRegex(RuntimeError,'take'):r.spin_once(0.)

    def test_rejects_nonfixed_and_async_nodes(self):
        r,n,e,got,takes=self.setup_reader({'A':deque([])})
        with self.assertRaises(ValueError):DirectReader(e,n,['B'])
        with self.assertRaises(ValueError):DirectReader(e,n,['A','A'])
        n.timers=[object()]
        with self.assertRaises(ValueError):DirectReader(e,n,['A'])
        n.timers=[]
        async def asynchronous(msg):return None
        n.subscriptions[0].callback=asynchronous
        with self.assertRaises(ValueError):DirectReader(e,n,['A'])

    def test_cleanup_and_timeout_semantics(self):
        r,n,e,got,takes=self.setup_reader({'A':deque([])})
        with self.assertRaises(ValueError):r.spin_once(.1)
        self.assertEqual(r.remove_node(n),17);self.assertIs(e.removed,n)
        self.assertTrue(r.shutdown(timeout_sec=0.));self.assertEqual(e.shutdown_kw,dict(timeout_sec=0.))


if __name__=='__main__':unittest.main()
