import unittest
from monitor_idle_pause import IdlePause


class IdlePauseTest(unittest.TestCase):
    def make(self, elapsed=150000):
        calls=[];clock=iter([1000000,1000000+elapsed])
        return IdlePause(lambda:next(clock),calls.append),calls

    def test_any_input_lane_with_work_prevents_sleep(self):
        for lane in range(7):
            p,c=self.make();before=(0,)*7;after=list(before);after[lane]=1
            self.assertFalse(p.step(before,tuple(after),True));self.assertEqual(c,[])

    def test_stop_or_signal_prevents_sleep_even_when_idle(self):
        p,c=self.make();self.assertFalse(p.step((7,)*7,(7,)*7,False));self.assertEqual(c,[])

    def test_idle_sleeps_once_and_records_actual_oversleep(self):
        p,c=self.make(2300000);self.assertTrue(p.step((8,)*7,(8,)*7,True))
        self.assertEqual(c,[.0001]);r=p.report();self.assertEqual(r['maximum_ns'],2300000)
        self.assertEqual(r['requested_ns'],100000);self.assertEqual(r['pauses'],1)

    def test_invalid_or_regressed_counter_cannot_authorize_sleep(self):
        for before,after,allowed in [((1,)*7,(0,)*7,True),((0,)*6,(0,)*6,True),((False,)*7,(False,)*7,True),([0]*7,[0]*7,True),((0,)*7,(0,)*7,1)]:
            p,c=self.make()
            with self.assertRaises(ValueError):p.step(before,after,allowed)
            self.assertEqual(c,[])

    def test_delegated_sleep_failure_propagates(self):
        def fail(_):raise RuntimeError('interrupted')
        p=IdlePause(lambda:1,fail)
        with self.assertRaisesRegex(RuntimeError,'interrupted'):p.step((0,)*7,(0,)*7,True)


if __name__=='__main__':unittest.main()
