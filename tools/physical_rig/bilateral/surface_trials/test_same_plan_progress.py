"""Independent-input and endpoint counterexamples; no ROS or hardware calls."""
import csv
import hashlib
import io
import unittest
from dataclasses import replace

from positive_full_cycle35_p164 import target_at
from same_plan_progress import (Binding, Plan, Raw, Progress, Witness,
                               EndpointReference, KEYS, TICK, FRESH, PAUSE)


def canonical():
    out = io.StringIO()
    writer = csv.writer(out)
    writer.writerow(('time', 'axis', *KEYS))
    for i in range(13001):
        t = target_at(i, 54380, .25195899024441815)
        writer.writerow((i / 500, 3, *(t[k] for k in KEYS)))
    data = out.getvalue().encode('ascii')
    return Plan(data, hashlib.sha256(data).hexdigest(), 54380, .25195899024441815)


def raw_for(plan, index, now, offset=0):
    code = int((plan.targets[index][0] + 12.5) * 65535 / 25) + offset
    return Raw(9, now - 1_000_000, bytes((0x13, code >> 8, code & 255,
                                       0x7f, 0xf7, 0xff, 25, 25)))


def target_for(r):
    return dict(source=r.binding.source, sequence=r.sequence, request_id=r.sequence,
                valid_for=.05, hold_until_lease_expiry=False, mode=1,
                **dict(zip(KEYS, r.target)))


class TestProgress(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plan = canonical()
        cls.binding = Binding(9, 'token9', 'source9', 10_000_000_000, 30, cls.plan.sha)

    def pair(self):
        return Progress(self.plan, self.binding), Witness(self.plan, self.binding)

    def step(self, p, w, elapsed, offset=0):
        now = self.binding.go_ns + elapsed
        index = min(12999, elapsed // TICK if p.last is None else
                    (p.last.phase_ns + now - p.last.checked_ns) // TICK)
        raw = raw_for(self.plan, index, now, offset)
        r = p.preview(raw, now)
        interval = (now + 10_000, now + 20_000)
        p.commit(raw, r, *interval)
        w.observe_raw(raw)
        w.observe_target(r, target_for(r), interval)
        self.assertEqual(p.last, w.progress.last)
        return raw, r, interval

    def prefix(self, p, w):
        for elapsed in range(0, 15_000_000_001, 10_000_000):
            self.step(p, w, elapsed)

    def test_complete_plan_and_bounded_raw_cache(self):
        p, w = self.pair()
        for elapsed in range(0, 26_000_000_001, 10_000_000):
            self.step(p, w, elapsed)
        self.assertEqual(p.last.phase_ns, 26_000_000_000)
        self.assertEqual(p.last.index, 12999)
        self.assertEqual(p.last.pause_ns, 0)
        self.assertEqual(len(w.raws), 256)
        with self.assertRaisesRegex(ValueError, 'clock/gap'):
            p.preview(raw_for(self.plan, 12999, p.last.checked_ns + 20_000_000),
                      p.last.checked_ns + 20_000_000)

    def test_receipt_mutations_and_failure_latch(self):
        mutations = [lambda r: replace(r, sequence=r.sequence + 1),
                     lambda r: replace(r, phase_ns=r.phase_ns + TICK),
                     lambda r: replace(r, phase_ns=0),
                     lambda r: replace(r, index=r.index + 1),
                     lambda r: replace(r, pause_ns=1),
                     lambda r: replace(r, binding=replace(r.binding, epoch=10)),
                     lambda r: replace(r, binding=replace(r.binding, token='other')),
                     lambda r: replace(r, binding=replace(r.binding, source='other')),
                     lambda r: replace(r, binding=replace(r.binding, plan_sha='a' * 64))]
        for mutate in mutations:
            with self.subTest(mutation=mutations.index(mutate)):
                p, w = self.pair()
                self.step(p, w, 0)
                now = self.binding.go_ns + TICK
                raw = raw_for(self.plan, 1, now)
                r = mutate(p.preview(raw, now))
                w.observe_raw(raw)
                with self.assertRaises(ValueError):
                    w.observe_target(r, target_for(r), (now + 10_000, now + 20_000))
                self.assertIsNotNone(w.failed)
                with self.assertRaises(ValueError):
                    w.observe_raw(raw)

    def test_duplicate_sequence_missing_raw_and_target_gain(self):
        p, w = self.pair()
        raw, r, interval = self.step(p, w, 0)
        with self.assertRaises(ValueError):
            w.observe_target(r, target_for(r), interval)
        for kind in ('missing', 'gain', 'source', 'request', 'clock', 'nan', 'bool'):
            with self.subTest(kind=kind):
                p, w = self.pair()
                now = self.binding.go_ns
                raw = raw_for(self.plan, 0, now)
                r = p.preview(raw, now)
                t = target_for(r)
                interval = (now + 10_000, now + 20_000)
                if kind != 'missing':
                    w.observe_raw(raw)
                if kind == 'gain': t['kp'] += .001
                if kind == 'source': t['source'] = 'another'
                if kind == 'request': t['request_id'] += 1
                if kind == 'clock': interval = (now - 1, now + 20_000)
                if kind == 'nan': t['velocity'] = float('nan')
                if kind == 'bool': t['velocity'] = False
                with self.assertRaises(ValueError):
                    w.observe_target(r, t, interval)

    def test_raw_rejections(self):
        now = self.binding.go_ns
        raw = raw_for(self.plan, 0, now)
        wrong = [replace(raw, frame_ns=now - FRESH), replace(raw, frame_ns=now + 1),
                 replace(raw, epoch=8), replace(raw, data=raw.data[:-1]),
                 replace(raw, data=bytes((3,)) + raw.data[1:]),
                 replace(raw, data=raw.data[:6] + bytes((48, 25))),
                 replace(raw, data=raw.data[:3] + bytes((0xff, 0xf7)) + raw.data[5:])]
        for r in wrong:
            with self.subTest(raw=r), self.assertRaises(ValueError):
                Progress(self.plan, self.binding).preview(r, now)
        p, w = self.pair()
        self.step(p, w, 0)
        old = w.progress.last_raw
        with self.assertRaises(ValueError):
            w.observe_raw(replace(old, data=old.data[:-1] + bytes((26,))))
        self.assertIsNotNone(w.failed)

    def test_stalled_plant_spends_pause_once_and_stops(self):
        p, w = self.pair()
        self.prefix(p, w)
        fixed_code = int((p.last.target[0] + 12.5) * 65535 / 25)
        pauses, complete = [], False
        for elapsed in range(15_010_000_000, 26_000_000_000, 10_000_000):
            now = self.binding.go_ns + elapsed
            raw = Raw(9, now - 1_000_000, bytes((0x13, fixed_code >> 8, fixed_code & 255,
                                              0x7f, 0xf7, 0xff, 25, 25)))
            try:
                r = p.preview(raw, now)
            except ValueError as error:
                self.assertEqual(str(error), 'Nonrenewable pause budget exhausted')
                complete = True
                break
            p.commit(raw, r, now + 10_000, now + 20_000)
            w.observe_raw(raw)
            w.observe_target(r, target_for(r), (now + 10_000, now + 20_000))
            pauses.append(r.pause_ns)
        self.assertTrue(complete)
        self.assertGreater(pauses[-1], PAUSE - 20_000_000)
        self.assertEqual(pauses, sorted(pauses))
        self.assertLess(p.last.phase_ns, 26_000_000_000)

    def test_inadmissible_hold_cannot_jump(self):
        p, w = self.pair()
        self.prefix(p, w)
        now = p.last.checked_ns + TICK
        # A large feedback jump makes even the already sent reference invalid.
        raw = raw_for(self.plan, p.last.index, now, offset=-100)
        with self.assertRaisesRegex(ValueError, 'Held reference inadmissible'):
            p.preview(raw, now)
        self.assertEqual(p.last.checked_ns, now - TICK)

    def test_preview_not_committed_and_publication_crossing(self):
        p, w = self.pair()
        now = self.binding.go_ns
        raw = raw_for(self.plan, 0, now)
        r = p.preview(raw, now)
        self.assertIsNone(p.last)
        self.assertEqual(r, p.preview(raw, now))
        with self.assertRaises(ValueError):
            p.commit(raw, r, now, raw.frame_ns + FRESH)
        self.assertIsNone(p.last)
        p.stop()
        with self.assertRaises(ValueError):
            p.preview(raw, now)

    def test_plan_and_receipt_types(self):
        with self.assertRaises(ValueError):
            Plan(b'changed', self.plan.sha, self.plan.anchor, self.plan.clearance)
        p, _ = self.pair()
        now = self.binding.go_ns
        r = p.preview(raw_for(self.plan, 0, now), now)
        with self.assertRaises(ValueError):
            replace(r, phase_ns=0.)


class TestEndpoint(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plan = canonical()
        cls.binding = Binding(9, 'token9', 'source9', 10_000_000_000, 30, cls.plan.sha)

    def test_endpoint_hard_fallback_is_not_normal_qualification(self):
        e = EndpointReference(self.binding, self.binding.go_ns - 50_000_000)
        self.assertEqual(e.poll(e.hard_ns - 1), 'none')
        self.assertEqual(e.poll(e.hard_ns), 'write_scheduled_zero')
        result = e.written(e.hard_ns + 1)
        self.assertFalse(result['normal_protocol_commit'])
        self.assertFalse(result['normal_release_qualified'])

    def test_endpoint_one_tightening_only(self):
        e = EndpointReference(self.binding, self.binding.go_ns - 50_000_000)
        now = self.binding.go_ns + 26_000_000_000
        args = (self.binding, 2, now, now + 30_000_000)
        e.commit(*args, now)
        e.commit(*args, now + 1)  # Identical receipt only; no deadline reset.
        with self.assertRaises(ValueError):
            e.commit(self.binding, 2, now + 2, now + 40_000_000, now + 2)
        self.assertEqual(e.endpoint_ns, now + 30_000_000)
        self.assertEqual(e.poll(e.endpoint_ns), 'write_scheduled_zero')
        self.assertTrue(e.written(e.endpoint_ns + 4_000_000)['normal_protocol_commit'])

    def test_endpoint_preemption_late_and_unbound_zero(self):
        e = EndpointReference(self.binding, self.binding.go_ns - 50_000_000)
        with self.assertRaises(ValueError):
            e.written(self.binding.go_ns)
        e.cancel()
        self.assertEqual(e.poll(e.hard_ns + 100_000_000), 'none')
        with self.assertRaises(ValueError):
            e.commit(self.binding, 2, e.hard_ns, e.hard_ns + 1, e.last_ns)
        e = EndpointReference(self.binding, self.binding.go_ns - 50_000_000)
        self.assertEqual(e.poll(e.hard_ns + 4_000_001), 'STOP')

    def test_commit_wrong_identity_early_extended_or_stale(self):
        now = self.binding.go_ns + 26_000_000_000
        cases = [(replace(self.binding, token='other'), 2, now, now + 30_000_000, now),
                 (self.binding, 3, now, now + 30_000_000, now),
                 (self.binding, 2, now - 20_000_000, now + 30_000_000, now),
                 (self.binding, 2, now, now + 10_000_000, now),
                 (self.binding, 2, now - 1, now + 30_000_000, now - 1),
                 (self.binding, 2, now + 5_990_000_000, now + 6_020_000_000,
                  now + 5_990_000_000)]
        for args in cases:
            e = EndpointReference(self.binding, self.binding.go_ns - 50_000_000)
            with self.subTest(args=args), self.assertRaises(ValueError):
                e.commit(*args)


if __name__ == '__main__':
    unittest.main()
