import unittest
from monitor_loop_pacer import LoopPacer


class LoopPacerTest(unittest.TestCase):
    def make(self,times):
        calls=[];it=iter(times)
        return LoopPacer(lambda:next(it),calls.append),calls

    def test_waits_only_remaining_part_of_period(self):
        p,c=self.make([100,400100,1100100]);p.begin();self.assertTrue(p.finish(True))
        self.assertAlmostEqual(c[0],.0006);self.assertEqual(p.report()['maximum_lateness_ns'],100000)

    def test_stop_or_withdrawal_bypasses_wait(self):
        p,c=self.make([100,200]);p.begin();self.assertFalse(p.finish(False));self.assertEqual(c,[])

    def test_overrun_does_not_sleep_or_build_catchup_debt(self):
        p,c=self.make([0,2000000,3000000,3250000,4000000]);p.begin();self.assertFalse(p.finish(True))
        p.begin();self.assertTrue(p.finish(True));self.assertEqual(c,[.00075])

    def test_records_oversleep_instead_of_claiming_hard_bound(self):
        p,c=self.make([0,100000,4000000]);p.begin();p.finish(True)
        self.assertEqual(p.maximum_lateness_ns,3000000);self.assertEqual(p.maximum_wait_ns,3900000)

    def test_missing_begin_and_clock_regression_are_errors(self):
        p,c=self.make([4,3])
        with self.assertRaises(ValueError):p.finish(True)
        p.begin()
        with self.assertRaises(ValueError):p.finish(True)
        self.assertEqual(c,[])

    def test_sleep_exception_propagates(self):
        def fail(_):raise OSError('sleep interrupted')
        p=LoopPacer(lambda:0,fail);p.begin()
        with self.assertRaisesRegex(OSError,'sleep interrupted'):p.finish(True)


if __name__=='__main__':unittest.main()
