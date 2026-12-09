import unittest
from types import SimpleNamespace
from monitor_runtime_trace import IntRing, RuntimeTrace, instrument_executor


class Clock:
    def __init__(self):self.n = 1000000000
    def __call__(self):self.n += 10;return self.n


class TraceTest(unittest.TestCase):
    def make(self):return RuntimeTrace(Clock(),Clock(),stage_capacity=2,feedback_capacity=2)

    def test_wrap_preserves_order_and_bound(self):
        ring=IntRing(2,2);size=len(ring.values)
        for i in range(7):ring.append((i,i+1))
        self.assertEqual(ring.report()['rows'],[[5,6],[6,7]])
        self.assertEqual(ring.report()['overwritten'],5)
        self.assertEqual(len(ring.values),size)

    def test_delegate_values_and_exceptions(self):
        t=self.make();seen=[]
        def call(*args,**kw):seen.append((args,kw));return object()
        answer=t.invoke(1,call,2,x=3)
        self.assertIsNotNone(answer);self.assertEqual(seen,[((2,),dict(x=3))])
        error=RuntimeError('original')
        def bad():raise error
        with self.assertRaises(RuntimeError)as raised:t.invoke(2,bad)
        self.assertIs(raised.exception,error);self.assertIsNone(t.open[2])
        self.assertTrue(t.report()['valid'])

    def test_clock_failure_does_not_mask_delegate(self):
        t=self.make()
        def broken():raise OSError('clock')
        t.wall=broken
        self.assertEqual(t.invoke(1,lambda:42),42)
        self.assertFalse(t.report()['valid'])
        with self.assertRaisesRegex(ValueError,'delegate'):t.invoke(1,lambda:(_ for _ in()).throw(ValueError('delegate')))

    def test_freeze_keeps_pending_stage_and_pre_stop_ring(self):
        t=self.make();token=t.enter(6);t.freeze('original',12.5)
        before=t.report();t.leave(6,token);t.loop();t.freeze('later',13.)
        after=t.report();self.assertEqual(before,after)
        self.assertIn('ab_feedback',after['unfinished_at_freeze'])

    def test_take_callback_identity_and_clock_bridge(self):
        t=self.make();msg=SimpleNamespace(motor_id=2,feedback_count=55,receive_time=1.)
        t.take(msg,dict(source_timestamp=80,received_timestamp=90));t.feedback(2,msg,1.1,lambda:150)
        row=t.report()['feedback']['rows'][0]
        self.assertEqual(row[:4],[2,55,1000000000,1100000000])
        self.assertEqual(row[5:7],[80,90]);self.assertEqual(row[8],150)
        msg.feedback_count=56;t.feedback(2,msg,1.2,lambda:200)
        self.assertFalse(t.report()['valid']);self.assertEqual(t.feedback_rows.total,1)

    def test_executor_keeps_take_result_and_exceptions(self):
        t=self.make();message=SimpleNamespace(motor_id=1,feedback_count=1,receive_time=1.)
        class Handle:
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def take_message(self,typ,raw):self.args=(typ,raw);return self.result
        h=Handle();h.result=(message,dict(received_timestamp=7))
        sub=SimpleNamespace(handle=h,msg_type='type',raw=False)
        e=instrument_executor(object,t)()
        self.assertIs(e._take_subscription(sub),message);self.assertEqual(h.args,('type',False))
        h.result=None;self.assertIsNone(e._take_subscription(sub))
        def broken(*args):raise RuntimeError('take failure')
        h.take_message=broken
        with self.assertRaisesRegex(RuntimeError,'take failure'):e._take_subscription(sub)

    def test_limits_and_bounded_long_run(self):
        with self.assertRaises(ValueError):IntRing(9000,1)
        t=self.make();size=t.report()['fixed_storage_bytes']
        for i in range(10000):t.invoke(1,lambda:None)
        r=t.report();self.assertEqual(r['fixed_storage_bytes'],size)
        self.assertEqual(r['stages']['retained'],2);self.assertEqual(r['statistics']['critical']['count'],10000)


if __name__=='__main__':unittest.main()
