"""Schedule semantics only; no simulated response is a physical qualification."""
import math
import unittest
from finite_cycle_schedule import Action, Evidence, IntervalProof, Schedule


class ScheduleTest(unittest.TestCase):
    def setUp(self):
        self.s = Schedule(100.)
        self.tick = 0

    def until(self, t, **kw):
        target = round(t * 500)
        result = None
        while self.tick <= target:
            now = 100. + self.tick / 500
            result = self.s.advance(now, Evidence(now, **kw))
            self.tick += 1
        return result

    def held(self):
        self.until(5.)
        d = self.until(5.002, contact_candidate=True)
        self.assertEqual(d.action, Action.HOLD)
        window = d.window
        self.until(10.5)
        d = self.until(10.502, held=IntervalProof(*window, True))
        self.assertEqual(d.action, Action.WITHDRAW)

    def free(self):
        self.held()
        self.until(18.)
        d = self.until(18.002, free_geometry=True)
        window = d.window
        self.until(20.5, free_geometry=True)
        d = self.until(20.502, free_geometry=True, free=IntervalProof(*window, True))
        self.assertEqual(d.action, Action.WAIT_MOTION)

    def test_complete_order_and_first_witness(self):
        self.free()
        self.until(23.498, free_geometry=True, motion_witness=True)
        d = self.until(23.5, free_geometry=True, motion_witness=True)
        self.assertEqual(d.action, Action.REMOVE_C)
        self.assertIs(self.s.advance(200., None), d)

    def test_clock_alone_never_proves_contact(self):
        d = self.until(10.)
        self.assertEqual(d.reason, 'contact_not_acquired_before_deadline')
        self.assertEqual(self.until(26., contact_candidate=True).action, Action.STOP)

    def test_late_candidate_does_not_extend_deadline(self):
        d = self.until(10., contact_candidate=False)
        self.assertEqual(self.until(10.002, contact_candidate=True), d)

    def test_held_window_cannot_be_cherry_picked(self):
        self.until(5.)
        d = self.until(5.002, contact_candidate=True)
        self.until(10.5)
        wrong = IntervalProof(d.window[0] + .1, d.window[1] + .1, True)
        d = self.until(10.502, held=wrong)
        self.assertEqual(d.reason, 'wrong_or_premature_held_window')

    def test_contact_candidate_is_not_held_pass(self):
        self.until(5.)
        self.until(5.002, contact_candidate=True)
        d = self.until(10.524, contact_candidate=True)
        self.assertEqual(d.reason, 'held_evidence_missing_or_late')

    def test_failed_held_does_not_retry(self):
        self.until(5.)
        d = self.until(5.002, contact_candidate=True)
        self.until(10.5)
        d = self.until(10.502, held=IntervalProof(*d.window, False))
        self.assertEqual(d.reason, 'first_held_window_failed')
        self.assertEqual(self.until(11., contact_candidate=True), d)

    def test_free_window_escape_does_not_select_another(self):
        self.held()
        self.until(18.)
        self.until(18.002, free_geometry=True)
        d = self.until(18.004, free_geometry=False)
        self.assertEqual(d.reason, 'first_free_window_left_free_region')
        self.assertEqual(self.until(22., free_geometry=True), d)

    def test_time_cannot_substitute_for_motion(self):
        self.free()
        d = self.until(25.9, free_geometry=True)
        self.assertEqual(d.reason, 'no_motion_witness_before_deadline')

    def test_reject_bad_evidence_and_clock(self):
        for now, e in [(100., Evidence(math.nan)), (100., Evidence(100.001)),
                       (100., Evidence(99.9)), (100., Evidence(100., contact_candidate=1)),
                       (math.nan, Evidence(100.)), (99., Evidence(99.))]:
            with self.subTest(now=now, evidence=e):
                self.assertEqual(Schedule(100.).advance(now, e).action, Action.STOP)

    def test_sparse_updates_cannot_bypass_stage_deadlines(self):
        self.assertEqual(self.s.advance(101., Evidence(101.)).reason, 'schedule_update_gap')

    def test_premature_proof_and_reordered_samples(self):
        self.assertEqual(self.s.advance(100., Evidence(100., held=IntervalProof(100., 103., True))).reason,
                         'proof_outside_its_stage')
        s = Schedule(100.)
        s.advance(100.002, Evidence(100.002))
        self.assertEqual(s.advance(100.004, Evidence(100.001)).action, Action.STOP)

    def test_global_deadline_always_wins(self):
        self.assertEqual(self.s.advance(126., Evidence(126., contact_candidate=True)).reason,
                         'fixed_GO_deadline')

    def test_late_held_proof_cannot_reopen_expired_window(self):
        self.until(5.)
        d = self.until(5.002, contact_candidate=True)
        window = d.window
        self.until(10.52)
        d = self.until(10.524, held=IntervalProof(*window, True))
        self.assertEqual(d.reason, 'held_evidence_missing_or_late')

    def test_invalid_free_proofs(self):
        for variant in ('wrong_window', 'failed', 'missing', 'premature'):
            with self.subTest(variant=variant):
                self.setUp()
                self.held()
                self.until(18.)
                window = self.until(18.002, free_geometry=True).window
                if variant == 'premature':
                    d = self.until(18.004, free_geometry=True, free=IntervalProof(*window, True))
                else:
                    self.until(20.5, free_geometry=True)
                    if variant == 'missing':
                        d = self.until(20.524, free_geometry=True)
                    else:
                        start = window[0] + (.1 if variant == 'wrong_window' else 0.)
                        d = self.until(20.502, free_geometry=True,
                                       free=IntervalProof(start, window[1], variant != 'failed'))
                self.assertEqual(d.action, Action.STOP)

    def test_withdrawal_cannot_wait_past_last_complete_free_window(self):
        self.held()
        d = self.until(23.4)
        self.assertEqual(d.reason, 'insufficient_time_for_free_window')

    def test_free_region_must_persist_until_release(self):
        self.free()
        d = self.until(20.504, motion_witness=True)
        self.assertEqual(d.reason, 'free_region_lost_before_release')


if __name__ == '__main__':
    unittest.main()
