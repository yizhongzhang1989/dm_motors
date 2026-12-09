import unittest
from dataclasses import FrozenInstanceError
from ac_moving_coast_policy import Policy, Sample, MS, FIRST_ELAPSED, LAST_ELAPSED, CAPACITY


def fill(p, now, axes=(1, 3), lag=0, reverse=False, gap=False, enabled=True):
    for j in range(61):
        if gap and 40 <= j <= 51:
            continue
        t = now-120*MS+2*j*MS
        if t+lag > now:
            continue
        for a in axes:
            code = 20000+(-1 if reverse else 1)*(j//5) if a == 1 else 50000-j//5
            p.observe(a, Sample(t, t+lag, code, int(enabled)), now)


class MovingPolicyTests(unittest.TestCase):
    def test_selected_moving_and_one_shot(self):
        p=Policy(0);fill(p,FIRST_ELAPSED);d=p.decide(FIRST_ELAPSED,True)
        self.assertEqual((d.kind,d.at,d.evidence.directed_bins),(1,FIRST_ELAPSED,((2,10),(2,10))))
        self.assertEqual(p.decide(FIRST_ELAPSED+MS,True),d)
        with self.assertRaises(FrozenInstanceError):d.kind=2

    def test_only_one_axis_cannot_release(self):
        for axis in (1,3):
            p=Policy(0);fill(p,FIRST_ELAPSED,axes=(axis,));self.assertEqual(p.decide(FIRST_ELAPSED,True).kind,0)

    def test_fault_takes_precedence(self):
        p=Policy(0);fill(p,FIRST_ELAPSED);self.assertEqual(p.decide(FIRST_ELAPSED,False).kind,0)

    def test_before_window(self):
        p=Policy(0);fill(p,FIRST_ELAPSED-1);self.assertEqual(p.decide(FIRST_ELAPSED-1,True).kind,0)

    def test_reverse_is_not_positive_span(self):
        p=Policy(0);fill(p,FIRST_ELAPSED,reverse=True);self.assertFalse(p.evidence(FIRST_ELAPSED).moving)

    def test_internal_gap(self):
        p=Policy(0);fill(p,FIRST_ELAPSED,gap=True);self.assertFalse(p.evidence(FIRST_ELAPSED).moving)

    def test_disabled_is_not_moving(self):
        p=Policy(0);fill(p,FIRST_ELAPSED,enabled=False);self.assertFalse(p.evidence(FIRST_ELAPSED).fresh)

    def test_exact_freshness_boundary(self):
        p=Policy(0);fill(p,FIRST_ELAPSED);self.assertFalse(p.evidence(FIRST_ELAPSED+20*MS).fresh)

    def test_delayed_samples_do_not_borrow_future(self):
        p=Policy(0);fill(p,FIRST_ELAPSED,lag=18*MS);e=p.evidence(FIRST_ELAPSED)
        self.assertTrue(e.fresh);self.assertEqual(e.counts[0][0],2);self.assertFalse(e.moving)

    def test_still_at_latest_falls_back(self):
        p=Policy(0)
        for j in range(51):
            t=LAST_ELAPSED-100*MS+2*j*MS
            for axis,code in ((1,20000),(3,50000)):p.observe(axis,Sample(t,t,code,1),t)
        d=p.decide(LAST_ELAPSED,True);self.assertEqual(d.kind,2);self.assertFalse(d.evidence.moving)

    def test_moving_at_latest_remains_informative(self):
        p=Policy(0);fill(p,LAST_ELAPSED);self.assertEqual(p.decide(LAST_ELAPSED,True).kind,1)

    def test_stale_latest_is_not_successful_fallback(self):
        p=Policy(0);fill(p,LAST_ELAPSED-20*MS);self.assertEqual(p.decide(LAST_ELAPSED,True).kind,0)

    def test_deadline_overrun(self):
        p=Policy(0);fill(p,LAST_ELAPSED+1)
        with self.assertRaisesRegex(ValueError,'Missed latest'):p.decide(LAST_ELAPSED+1,True)

    def test_future_and_malformed_samples(self):
        for axis,s,now in [(2,Sample(1,1,1,1),1),(1,Sample(2,1,1,1),2),(1,Sample(1,2,1,1),1),
                           (1,Sample(1,1,65536,1),1),(1,Sample(1,1,-1,1),1),(1,Sample(1,1,1,2),1),
                           (1,Sample(1.,1,1,1),1),(True,Sample(1,1,1,1),1)]:
            with self.subTest(sample=s,axis=axis),self.assertRaises(ValueError):Policy(0).observe(axis,s,now)

    def test_regression_rejected_even_after_old_history_pruned(self):
        p=Policy(0);p.observe(1,Sample(1,1,1,1),200*MS)
        with self.assertRaises(ValueError):p.observe(1,Sample(1,2,1,1),200*MS)

    def test_callback_and_decision_clock_regression(self):
        p=Policy(0);p.observe(1,Sample(1,1,1,1),10)
        with self.assertRaises(ValueError):p.decide(9,True)
        p.decide(10,True)
        with self.assertRaises(ValueError):p.observe(3,Sample(2,2,2,1),9)

    def test_overload_rejected_instead_of_silent_drop(self):
        p=Policy(0)
        for i in range(CAPACITY):p.observe(1,Sample(i,i,1,1),i)
        with self.assertRaisesRegex(ValueError,'capacity'):p.observe(1,Sample(CAPACITY,CAPACITY,1,1),CAPACITY)

    def test_boolean_and_float_clocks_rejected(self):
        for value in (True,0.,-1):
            with self.assertRaises(ValueError):Policy(value)
        with self.assertRaises(ValueError):Policy(0).decide(1,1)

    def test_out_and_back_not_directed_progress(self):
        p=Policy(0)
        for j in range(51):
            t=FIRST_ELAPSED-100*MS+j*2*MS;n=j if j<=25 else 50-j
            p.observe(1,Sample(t,t,20000+n,1),t);p.observe(3,Sample(t,t,50000-n,1),t)
        self.assertEqual(p.evidence(FIRST_ELAPSED).directed_bins[0][1],0)
        self.assertFalse(p.evidence(FIRST_ELAPSED).moving)


if __name__ == '__main__':
    unittest.main()
