"""Regression checks for independent arrival, raw lineage and original pose."""
import copy
import unittest
from feedback_pose_release import RawArrival, ReleaseBinding, BIN
from audit_feedback_pose_wire import join_feedback, disabled_tail
from pose_prepared_pair_entry import verify_pose


def frame(axis, ns, code, status):
    return dict(can_id=0, length=8, fd=False, error=False, extended=False, rtr=False,
                received_steady=ns, data=[axis | status << 4, code >> 8, code & 255, 0x7f, 0xf7, 0xff, 25, 25])


def raw_row(axis, ns, code, status):
    f = frame(axis, ns, code, status)
    f['data_hex'] = bytes(f.pop('data')).hex()
    return f


class PoseIntegration(unittest.TestCase):
    def history(self, mutate=lambda a, i, c: c, skip=lambda a, i: False):
        h = RawArrival({1: 45000*BIN-12.5, 3: 51000*BIN-12.5})
        for i in range(301):
            ns = 100_000_000_000+i*2_000_000
            for a, code in ((1, 45000), (3, 51000)):
                if not skip(a, i):
                    h.observe(frame(a, ns, mutate(a, i, code), 0 if a == 1 else 1), ns*1e-9+.001)
        return h

    def event(self):
        return dict(type='POSE_UNLOAD', started=100., unload_start=100.6, endpoint=101.6,
                    source='selected-C', epoch=5, revision=300, original_a=45000*BIN-12.5,
                    original_c=51000*BIN-12.5, reference=(51000+.5)*BIN-12.5)

    def bind(self, event=None, history=None):
        b = ReleaseBinding(100., direction_c=-1, evidence_deadline=.008)
        b.accept(self.event() if event is None else event, 100.601, history=self.history() if history is None else history,
                 source='selected-C', epoch=5)
        return b

    def test_whole_raw_arrival_and_future_endpoint(self):
        b = self.bind()
        self.assertEqual(b.event_time, 101.6)
        self.assertGreaterEqual(b.verified['arrival']['axes']['1']['samples'], 250)
        self.assertIsNone(b.first_transition)
        b.transition(101.601)
        self.assertEqual(b.first_transition, 101.601)

    def test_no_interior_gap_or_cropped_history(self):
        for skip in (lambda a, i: 150 <= i <= 155, lambda a, i: i < 100, lambda a, i: i > 295):
            with self.subTest(skip=skip):
                with self.assertRaises(ValueError):
                    self.bind(history=self.history(skip=skip))

    def test_original_reference_and_settling_are_separate(self):
        for fn in (lambda a, i, c: c+3, lambda a, i, c: c+(2 if i % 2 else -2)):
            with self.assertRaises(ValueError):
                self.bind(history=self.history(mutate=fn))
        event = self.event(); event['original_a'] += BIN
        with self.assertRaisesRegex(ValueError, 'shifted'):
            self.bind(event=event)

    def test_wrong_epoch_source_or_deadline_rejected(self):
        for key, value in [('epoch', 6), ('source', 'other'), ('started', 99.), ('endpoint', 101.7), ('revision', 0)]:
            event = self.event(); event[key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.bind(event=event)

    def test_missing_notice_and_early_late_transition_fail(self):
        with self.assertRaises(ValueError):
            ReleaseBinding(100., direction_c=-1).tick(106.)
        for stamp in (101.599, 101.609):
            with self.assertRaises(ValueError):
                self.bind().transition(stamp)

    def test_later_neutral_states_preserve_first_transition_deadline(self):
        b = self.bind()
        b.transition(101.601)
        for stamp in (101.607, 101.610, 101.700):
            b.transition(stamp)
            self.assertEqual(b.first_transition, 101.601)
            self.assertIsNone(b.failure)
        with self.assertRaises(ValueError):
            b.transition(101.699)  # Repeated state still cannot reverse time.
        with self.assertRaises(ValueError):
            self.bind().transition(101.610)  # A late first observation remains late.

    def test_enabled_A_or_raw_replay_rejected(self):
        h = self.history()
        with self.assertRaises(ValueError):
            h.observe(frame(1, 100_602_000_000, 45000, 1), 100.603)
        with self.assertRaises(ValueError):
            h.observe(frame(3, 100_600_000_000, 51000, 1), 100.601)

    def test_source_trace_needs_exact_independent_packet(self):
        v = 2047*100/4095-50
        lines = [f'A 100000000000 45000 {v!r} 0 25 25', f'C 100000000000 51000 {v!r} 1 25 25']
        rows = [raw_row(1, 100_000_000_000, 45000, 0), raw_row(3, 100_000_000_000, 51000, 1)]
        self.assertEqual(join_feedback(lines, rows)[0], {1: 1, 3: 1})
        for bad in (rows[:1], rows+rows[:1], [raw_row(1, 100_000_000_000, 45001, 0), rows[1]]):
            with self.assertRaises(ValueError):
                join_feedback(lines, bad)

    def test_full_disabled_tail_brackets_endpoints(self):
        rows = [raw_row(a, 100_000_000_000+i*10_000_000, 40000, 0) for i in range(203) for a in (1, 2, 3)]
        self.assertEqual(set(disabled_tail(rows, 100.005, 102.005)), {'1', '2', '3'})
        for bad in (rows[3:], rows[:-6], rows[:300]+rows[306:]):
            with self.assertRaises(ValueError):
                disabled_tail(bad, 100.005, 102.005)
        active = copy.deepcopy(rows); active[300]['data_hex'] = raw_row(1, active[300]['received_steady'], 40000, 1)['data_hex']
        with self.assertRaises(ValueError):
            disabled_tail(active, 100.005, 102.005)

    def test_actual_original_pose_not_latest_entry(self):
        origins = {'1': 5., '3': 8.}
        initial = dict(snapshot={port: dict(state=dict(native_position=origins[a], phase=0, status=0, target_active=False, active_source=''))
                                 for a, port in (('1', '8081'), ('3', '8088'))})
        self.assertEqual(verify_pose(initial, origins)['1']['error_rad'], 0.)
        for axis, port in (('1', '8081'), ('3', '8088')):
            for delta in (-2*BIN, 2*BIN):
                changed = copy.deepcopy(initial); changed['snapshot'][port]['state']['native_position'] += delta
                verify_pose(changed, origins)
            for delta in (-3*BIN, 3*BIN):
                changed = copy.deepcopy(initial); changed['snapshot'][port]['state']['native_position'] += delta
                with self.assertRaises(ValueError):
                    verify_pose(changed, origins)


if __name__ == '__main__':
    unittest.main()
