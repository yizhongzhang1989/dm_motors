from collections import deque
import unittest
from ac_critical_source_drain import CriticalSourceDrain


class Sub:
    msg_type = object
    raw = False
    def __init__(self, rows):
        self.rows = deque(rows)
        self.handle = self
        self.reads = 0
    def __enter__(self):return self
    def __exit__(self, *args):pass
    def take_message(self, typ, raw):
        self.reads += 1
        return (self.rows.popleft(), {}) if self.rows else None


class CriticalDrainTests(unittest.TestCase):
    def test_inactive_does_not_consume_and_active_reuses_same_reader(self):
        seen=[];d=CriticalSourceDrain();a=Sub(['request']);b=Sub(['reply'])
        d.add(a,seen.append);d.add(b,seen.append)
        self.assertEqual(d.drain(False),0);self.assertEqual(a.reads+b.reads,0)
        self.assertEqual(d.drain(True),2);self.assertEqual(seen,['request','reply'])
        self.assertEqual(d.drain(True),0);self.assertEqual(seen,['request','reply'])

    def test_round_robin_and_take_budget_with_backlog(self):
        seen=[];d=CriticalSourceDrain(clock=lambda:0.)
        d.add(Sub(['request']*100),seen.append);d.add(Sub(['reply']*100),seen.append)
        self.assertEqual(d.drain(True),8)
        self.assertEqual(seen,['request','reply']*4)

    def test_time_budget_cannot_silently_discard_next_message(self):
        t=[0.];seen=[];d=CriticalSourceDrain(clock=lambda:t[0])
        def callback(row):seen.append(row);t[0]+=.0005
        a=Sub([1,3]);b=Sub([2,4]);d.add(a,callback);d.add(b,callback)
        self.assertEqual(d.drain(True),1);self.assertEqual(seen,[1])
        self.assertEqual(d.drain(True),1);self.assertEqual(seen,[1,2])
        self.assertEqual(list(a.rows),[3]);self.assertEqual(list(b.rows),[4])

    def test_callback_failure_propagates_and_registration_is_exact(self):
        d=CriticalSourceDrain();a=Sub([1]);d.add(a,lambda row:(_ for _ in ()).throw(ValueError('bad source')))
        with self.assertRaises(ValueError):d.add(a,lambda row:None)
        with self.assertRaises(ValueError):d.drain(True)
        d.add(Sub([]),lambda row:None)
        with self.assertRaises(ValueError):d.add(Sub([]),lambda row:None)
        with self.assertRaisesRegex(ValueError,'bad source'):d.drain(True)


if __name__ == '__main__':unittest.main()
