import copy
from dataclasses import replace
import math
import unittest

from unloaded_moving_release import Observation, Trigger, Witness, ReleaseBinding, POSITION_BIN


def packets(transform=None, stop_at=123.8):
    rows = []
    for j in range(251):
        t = 123.3+j*.002
        if t > stop_at:
            break
        for axis in (1, 2, 3):
            direction = 1 if axis == 3 else -1
            q = {1:4.2, 2:-333., 3:9.95}[axis]+direction*(j//4)*POSITION_BIN
            o = Observation(axis, 100+j, t, t+axis*.0001, q, True, True)
            rows.append(transform(o) if transform else o)
    return rows


def selected(delay=0):
    detector = Trigger(100.)
    selected_rows = []
    for p in packets():
        selected_rows.append(p)
        event = detector.observe(p)
        if event:
            return [replace(p, arrival_time=p.arrival_time+delay) for p in selected_rows], event
    raise AssertionError('Fixture produced no motion event')


def observed(rows):
    w = Witness(100.)
    for p in rows:
        w.observe(p)
    return w


class TriggerTest(unittest.TestCase):
    def test_real_quantized_multiturn_positions_and_one_shot(self):
        rows, event = selected()
        self.assertGreaterEqual(event['host_time'], 123.5)
        self.assertLess(event['host_time'], 125.9)
        self.assertEqual(set(event['axes']), {'1', '2', '3'})
        t = Trigger(100.)
        events = [e for p in packets() if (e := t.observe(p)) is not None]
        self.assertEqual(events, [event])

    def test_static_missing_slave_reverse_and_oscillation_do_not_trigger(self):
        for mode in ('static', 'slave_static', 'reverse', 'oscillation', 'inactive', 'invalid_absolute'):
            def transform(p):
                if mode == 'static' or (mode == 'slave_static' and p.axis == 2):
                    return replace(p, position=0.)
                if mode == 'reverse':
                    return replace(p, position=-p.position)
                if mode == 'oscillation':
                    return replace(p, position=(p.sequence % 2)*POSITION_BIN)
                if mode == 'inactive':
                    return replace(p, target_active=False)
                if mode == 'invalid_absolute':
                    return replace(p, absolute_valid=False)
                return p
            t = Trigger(100.)
            for p in packets(transform):
                self.assertIsNone(t.observe(p), mode)

    def test_movement_before_window_cannot_supply_twenty_ms_progress(self):
        def transform(p):
            q = (6*POSITION_BIN if p.receive_time >= 123.4799 else 0.)*(1 if p.axis == 3 else -1)
            return replace(p, position=q)
        t = Trigger(100.)
        for p in packets(transform, stop_at=123.502):
            self.assertIsNone(t.observe(p))

    def test_future_and_bad_identity_rejected_before_mutation(self):
        t = Trigger(100.)
        p = packets()[0]
        for bad in (replace(p, axis=True), replace(p, sequence=True), replace(p, position=math.nan),
                    replace(p, receive_time=p.arrival_time+.001), replace(p, target_active=1)):
            with self.assertRaises(ValueError):
                t.observe(bad)
        self.assertEqual(t.last, {})
        t.observe(p)
        with self.assertRaises(ValueError):
            t.observe(p)

    def test_expired_window_and_stale_arrivals_do_not_trigger(self):
        for shift, lag in ((3., 0), (0, .021)):
            t = Trigger(100.)
            for p in packets():
                p = replace(p, receive_time=p.receive_time+shift, arrival_time=p.arrival_time+shift+lag)
                self.assertIsNone(t.observe(p))


class WitnessTest(unittest.TestCase):
    def test_observer_only_mode_keeps_all_packets_and_independent_verification(self):
        rows, event = selected(.001)
        selecting, observing = Witness(100.), Witness(100.)
        for p in rows:
            selecting.observe(p)
            self.assertIsNone(observing.observe(p, select_event=False))
            self.assertEqual(selecting.detector.histories, observing.detector.histories)
            self.assertEqual(selecting.detector.last, observing.detector.last)
        self.assertIsNone(observing.detector.event)
        self.assertEqual(selecting.verify(event, event['host_time']+.002),
                         observing.verify(event, event['host_time']+.002))
        with self.assertRaises(ValueError):
            observing.observe(rows[-1], select_event=False)
        before = copy.deepcopy(observing.detector.last)
        with self.assertRaises(ValueError):
            observing.observe(rows[-1], select_event=1)
        self.assertEqual(observing.detector.last, before)

    def test_independent_arrivals_and_raw_interval_identity(self):
        rows, event = selected(.001)
        proof = observed(rows).verify(event, event['host_time']+.002)
        self.assertTrue(proof['motion_witness'])
        self.assertEqual(proof['event'], event)
        self.assertEqual(set(proof['packets']['2']), {'0.02', '0.1'})

    def test_packet_arriving_later_can_be_pending_without_fabrication(self):
        rows, event = selected(.001)
        w = observed(rows[:-1])
        self.assertIsNone(w.verify(event, event['host_time']+.001))
        w.observe(rows[-1])
        self.assertIsNotNone(w.verify(event, event['host_time']+.002))

    def test_forged_motion_counts_times_and_schema_rejected(self):
        rows, original = selected()
        w = observed(rows)
        mutations = [lambda e:e.update(protocol='unloaded_fixed26_v1'), lambda e:e.update(relative_time=0.),
                     lambda e:e['axes'].pop('2'), lambda e:e['axes']['1'].update(last_feedback_count=True),
                     lambda e:e['axes']['1']['windows']['0.1'].update(directed_bins=999.),
                     lambda e:e['axes']['1']['windows']['0.02'].update(first_receive_time=e['host_time']-.0201),
                     lambda e:e['axes']['1']['windows']['0.1'].update(samples=1),
                     lambda e:e['axes']['1'].update(latest_host_time=e['host_time']+.001)]
        for mutate in mutations:
            e = copy.deepcopy(original)
            mutate(e)
            with self.assertRaises(ValueError):
                w.verify(e, original['host_time']+.002)

    def test_missing_interval_inactive_packet_and_future_arrival_rejected(self):
        rows, event = selected()
        for mode in ('gap', 'inactive', 'future'):
            changed = []
            for j, p in enumerate(rows):
                if mode == 'gap' and j == len(rows)-13:
                    continue
                if mode == 'inactive' and j == len(rows)-13:
                    p = replace(p, target_active=False)
                if mode == 'future':
                    p = replace(p, arrival_time=p.arrival_time+.003)
                changed.append(p)
            with self.assertRaises(ValueError):
                observed(changed).verify(event, event['host_time']+.002)


class BindingTest(unittest.TestCase):
    def make(self, complete=True):
        rows, event = selected(.001)
        b = ReleaseBinding(100.)
        for p in rows if complete else rows[:-1]:
            b.witness.observe(p)
        return b, rows, event

    def test_proposal_before_or_after_transition_with_fixed_deadline(self):
        for before in (True, False):
            b, _, e = self.make()
            if before:
                b.transition(e['host_time']+.001)
            self.assertIsNotNone(b.propose(e, e['host_time']+.002))
            b.transition(e['host_time']+.003)
            self.assertEqual(b.event_time, e['host_time'])
            self.assertTrue(b.tick(130.)['motion_witness'])

    def test_missing_event_or_packet_latches_failure(self):
        b, rows, e = self.make(False)
        self.assertIsNone(b.propose(e, e['host_time']+.001))
        with self.assertRaises(ValueError):
            b.tick(e['host_time']+.0041)
        b.witness.observe(rows[-1])
        with self.assertRaises(ValueError):
            b.tick(e['host_time']+.005)
        b = ReleaseBinding(100.)
        b.transition(123.6)
        with self.assertRaises(ValueError):
            b.tick(123.6041)
        with self.assertRaises(ValueError):
            b.tick(126.)

    def test_no_motion_falls_back_at_twenty_six_without_motion_credit(self):
        b = ReleaseBinding(100.)
        self.assertIsNone(b.tick(125.99))
        self.assertEqual(b.plan_end, 126.)
        proof = b.tick(126.)
        self.assertFalse(proof['motion_witness'])
        b.transition(126.001)
        self.assertFalse(b.tick(133.)['motion_witness'])
        self.assertEqual(b.event_time, 126.)

    def test_absent_fallback_transition_and_early_transition_fail(self):
        with self.assertRaises(ValueError):
            ReleaseBinding(100.).tick(126.0041)
        for when in (123.499, 125.95):
            with self.assertRaises(ValueError):
                ReleaseBinding(100.).transition(when)

    def test_late_repeat_and_regression_proposals_fail(self):
        for mode in ('late', 'repeat', 'regression', 'postfallback'):
            b, _, event = self.make()
            if mode == 'repeat':
                b.propose(event, event['host_time']+.001)
            if mode == 'regression':
                b.tick(event['host_time']+.003)
            if mode == 'postfallback':
                b.tick(126.)
            with self.assertRaises(ValueError):
                b.propose(event, event['host_time']+(.005 if mode == 'late' else .002))


if __name__ == '__main__':
    unittest.main()
