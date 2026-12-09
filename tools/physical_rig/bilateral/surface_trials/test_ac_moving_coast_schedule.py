"""Timing, causal availability and nonrenewable deadline regression checks."""
import unittest

from ac_moving_coast_policy import Sample, MS, FIRST_ELAPSED, LAST_ELAPSED
from ac_moving_coast_schedule import Schedule, ISSUANCE_WINDOW


def fill(schedule, end=FIRST_ELAPSED, moving=True, lag=0):
    for i in range(51):
        t = end - 100 * MS + i * 2 * MS
        for axis, direction, base in ((1, 1, 20000), (3, -1, 50000)):
            schedule.offer(axis, Sample(t, t+lag,
                base + direction*(i//10 if moving else 0), 1), t+lag)


class ScheduleTests(unittest.TestCase):
    def test_on_time_witness(self):
        s = Schedule(0); fill(s)
        r = s.poll(FIRST_ELAPSED, True)
        self.assertEqual((r.decision.kind, r.decision.at), (1, FIRST_ELAPSED))
        self.assertEqual(r.decision.evidence.directed_bins, ((1, 5), (1, 5)))
        self.assertEqual(s.check_issue(FIRST_ELAPSED+ISSUANCE_WINDOW), r)

    def test_late_service_keeps_original_deadline(self):
        s = Schedule(0); fill(s)
        r = s.poll(FIRST_ELAPSED+3*MS, True)
        self.assertEqual(r.latest_issue, FIRST_ELAPSED+4*MS)
        with self.assertRaisesRegex(ValueError, 'original decision window'):
            s.check_issue(FIRST_ELAPSED+4*MS+1)

    def test_no_renewal_from_repoll(self):
        s = Schedule(0); fill(s)
        r = s.poll(FIRST_ELAPSED, True)
        self.assertIs(s.poll(FIRST_ELAPSED+4*MS, True), r)
        with self.assertRaisesRegex(ValueError, 'deadline missed'):
            s.poll(FIRST_ELAPSED+4*MS+1, True)

    def test_missed_tick_stops_even_without_motion(self):
        s = Schedule(0); fill(s, moving=False)
        with self.assertRaisesRegex(ValueError, 'service deadline'):
            s.poll(FIRST_ELAPSED+4*MS+1, True)

    def test_late_received_motion_cannot_qualify_earlier_tick(self):
        s = Schedule(0); fill(s, moving=False)
        t = FIRST_ELAPSED+MS
        s.offer(1, Sample(t, t, 20005, 1), t)
        s.offer(3, Sample(t, t, 49995, 1), t)
        self.assertIsNone(s.poll(t, True))
        self.assertEqual(s.evaluations, 1)
        r = s.poll(FIRST_ELAPSED+2*MS, True)
        self.assertEqual(r.decision.at, FIRST_ELAPSED+2*MS)

    def test_phase_one_has_exact_common_fallback(self):
        s = Schedule(0, MS)
        for t in range(FIRST_ELAPSED-100*MS, LAST_ELAPSED+MS, MS):
            if t % (2*MS) == 0:
                for a, code in ((1, 20000), (3, 50000)):
                    s.offer(a, Sample(t, t, code, 1), t)
            r = s.poll(t, True)
            if r: break
        self.assertEqual((r.decision.kind, r.decision.at), (2, LAST_ELAPSED))

    def test_stale_at_cutoff_cannot_use_fresh_future_batch(self):
        s = Schedule(0)
        fill(s, end=FIRST_ELAPSED-20*MS)
        t = FIRST_ELAPSED+MS
        s.offer(1, Sample(t, t, 20006, 1), t)
        s.offer(3, Sample(t, t, 49994, 1), t)
        with self.assertRaisesRegex(ValueError, 'fresh matched feedback'):
            s.poll(t, True)

    def test_guard_failure_precedes_witness(self):
        s = Schedule(0); fill(s)
        with self.assertRaisesRegex(ValueError, 'not healthy'):
            s.poll(FIRST_ELAPSED, False)
        with self.assertRaisesRegex(ValueError, 'not healthy'):
            s.poll(FIRST_ELAPSED, True)

    def test_clock_regression_latches(self):
        s = Schedule(0); s.poll(10, True)
        with self.assertRaisesRegex(ValueError, 'clock'):
            s.poll(9, True)
        with self.assertRaisesRegex(ValueError, 'clock'):
            s.poll(11, True)

    def test_delivered_time_cannot_be_backdated(self):
        s = Schedule(0)
        with self.assertRaisesRegex(ValueError, 'actual match availability'):
            s.offer(1, Sample(10, 11, 20000, 1), 12)

    def test_acquisition_replay_rejected_after_horizon_pruned(self):
        s = Schedule(0)
        s.offer(1, Sample(0, 0, 20000, 1), 0)
        s.poll(500*MS, True)
        with self.assertRaisesRegex(ValueError, 'replay/regression'):
            s.offer(1, Sample(0, 500*MS, 20000, 1), 500*MS)

    def test_startup_history_stays_bounded(self):
        s = Schedule(0)
        for t in range(0, FIRST_ELAPSED, 2*MS):
            for a, code in ((1, 20000), (3, 50000)):
                s.offer(a, Sample(t, t, code, 1), t)
            s.poll(t, True)
        self.assertLessEqual(len(s.pending), 122)

    def test_pending_overload_is_fault(self):
        s = Schedule(0)
        with self.assertRaisesRegex(ValueError, 'capacity'):
            for i in range(513):
                t = FIRST_ELAPSED-1000+i
                s.offer(1, Sample(t, t, 20000, 1), t)

    def test_no_issue_without_decision(self):
        with self.assertRaisesRegex(ValueError, 'original decision window'):
            Schedule(0).check_issue(0)

    def test_no_new_observation_after_decision(self):
        s = Schedule(0); fill(s); s.poll(FIRST_ELAPSED, True)
        with self.assertRaisesRegex(ValueError, 'after stop decision'):
            s.offer(1, Sample(FIRST_ELAPSED+1, FIRST_ELAPSED+1, 20005, 1),
                    FIRST_ELAPSED+1)

    def test_selected_phases_and_integer_clocks_only(self):
        for phase in (True, 1., 1, 2*MS):
            with self.subTest(phase=phase), self.assertRaises(ValueError):
                Schedule(0, phase)
        for clock in (True, 1., -1):
            with self.subTest(clock=clock), self.assertRaises(ValueError):
                Schedule(0).poll(clock, True)


if __name__ == '__main__':
    unittest.main()
