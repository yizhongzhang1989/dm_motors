import unittest
from collections import deque
from post_stop_capture_drain import CaptureDrain

class Sub:
    msg_type=object
    raw=False
    def __init__(self,rows):self.handle=self;self.rows=deque(rows)
    def __enter__(self):return self
    def __exit__(self,*args):pass
    def take_message(self,*args):return (self.rows.popleft(),None) if self.rows else None

class DrainTest(unittest.TestCase):
    def test_round_robin_bounded_backlog_keeps_original_values(self):
        d=CaptureDrain(clock=lambda:0.);got=[]
        for axis in range(3):d.add(Sub([(axis,i)for i in range(20)]),got.append)
        self.assertEqual(d.drain(True),12)
        self.assertEqual(got,[(axis,i)for i in range(4)for axis in range(3)])
        self.assertEqual(d.report()['additional_readers'],0)
    def test_empty_queues_finish_after_one_round(self):
        d=CaptureDrain(clock=lambda:0.)
        for _ in range(3):d.add(Sub([]),lambda _:None)
        self.assertEqual(d.drain(True),0);self.assertEqual(d.takes,3)
    def test_time_budget_cannot_be_extended_by_nonempty_queues(self):
        tick=[0.]
        def clock():tick[0]+=.00021;return tick[0]
        d=CaptureDrain(clock=clock);got=[]
        for _ in range(3):d.add(Sub(list(range(100))),got.append)
        d.drain(True);self.assertEqual(len(got),2)
    def test_missing_duplicate_or_extra_subscription_rejected(self):
        d=CaptureDrain();s=Sub([]);d.add(s,lambda _:None)
        with self.assertRaises(ValueError):d.add(s,lambda _:None)
        with self.assertRaises(ValueError):d.drain(True)
        for _ in range(2):d.add(Sub([]),lambda _:None)
        with self.assertRaises(ValueError):d.add(Sub([]),lambda _:None)
if __name__=='__main__':unittest.main(verbosity=2)
