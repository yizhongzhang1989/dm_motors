import unittest
from collections import deque
from types import SimpleNamespace
from ac_recorder_fair_drain import FairDrain


class Handle:
    def __init__(self, queue, clock):
        self.queue=deque(queue); self.clock=clock
    def __enter__(self): return self
    def __exit__(self, *args): pass
    def take_message(self, typ, raw):
        self.clock[0]+=.0001
        return (self.queue.popleft(),None) if self.queue else None


class FairDrainTests(unittest.TestCase):
    def make(self, queues, budget=.001, steps=64):
        clock=[1.]; got=[]; d=FairDrain(lambda:clock[0],budget,steps)
        for i,q in enumerate(queues):
            sub=SimpleNamespace(handle=Handle(q,clock),msg_type=int,raw=False)
            d.add(sub,lambda x,i=i:got.append((i,x)),str(i))
        return d,clock,got

    def test_hot_queue_does_not_starve_other_axis_or_reset_cursor(self):
        d,clock,got=self.make([range(20),range(3),range(3)],budget=.00015)
        for _ in range(10):d.pump()
        self.assertEqual(got[:6],[(0,0),(1,0),(2,0),(0,1),(1,1),(2,1)])
        self.assertEqual([x for axis,x in got if axis==0],list(range(7)))
        self.assertEqual([x for axis,x in got if axis==1],list(range(3)))

    def test_empty_pass_and_first_available_interval(self):
        d,clock,got=self.make([[],[]]);self.assertTrue(d.pump())
        empty=d.report()['topics']['1']['last_empty']
        d.entries[1]['subscription'].handle.queue.append(42)
        self.assertTrue(d.pump())
        e=d.report()['topics']['1']
        self.assertEqual(e['previous_empty_before_first'],empty)
        self.assertGreater(e['first_nonempty'],empty)
        self.assertEqual(got,[(1,42)])

    def test_callback_failure_is_not_swallowed(self):
        d,clock,got=self.make([[1]])
        def fail(msg):raise RuntimeError('record failed')
        d.entries[0]['callback']=fail
        with self.assertRaises(RuntimeError):d.pump()

    def test_slow_callback_overshoot_is_reported_without_extra_take(self):
        d,clock,got=self.make([[1,2],[3]])
        def slow(msg):clock[0]+=.005;got.append(msg)
        d.entries[0]['callback']=slow
        self.assertFalse(d.pump())
        self.assertEqual(got,[1]);self.assertEqual(d.cursor,1)
        self.assertGreater(d.report()['max_elapsed'],.005)

    def test_step_limit_does_not_claim_empty(self):
        d,clock,got=self.make([[1],[],[]],steps=1)
        self.assertFalse(d.pump());self.assertEqual(got,[(0,1)])

    def test_repeated_topic_rejected(self):
        d,clock,got=self.make([[]])
        with self.assertRaises(ValueError):d.add(d.entries[0]['subscription'],lambda x:None,'0')
