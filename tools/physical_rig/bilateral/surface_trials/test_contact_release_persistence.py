import copy
import dataclasses
import unittest

from contact_release_margin import MarginUnloadTrigger
from contact_release_persistence import PersistentUnloadTrigger, derive_witness
from contact_release_trigger import Observation, POSITION_BIN
import contact_release_witness as base

Witness, Binding = derive_witness(base)


def stream(face='lower', chatter=False, resume=False):
    sign = 1 if face == 'lower' else -1
    boundary = -334.6786850441074 if face == 'lower' else -328.99126610741183
    yield Observation(2, 99, 7.8, 7.8, boundary, True, True)
    for i in range(160):
        t = 8.+i*.002
        for axis in (1, 2, 3):
            steps = i//3
            if axis == 2 and chatter:
                steps = (i % 2) if not resume or i < 80 else (i-80)//3
            direction = sign if axis != 3 else -sign
            q = (boundary+sign*3*POSITION_BIN if axis == 2 else 5.)+direction*steps*POSITION_BIN
            yield Observation(axis, 100+i, t, t+.0002, q, True, True)


class PersistentTests(unittest.TestCase):
    def test_waits_for_long_window_then_latches(self):
        for face in ('lower', 'upper'):
            d=PersistentUnloadTrigger(0.,face);old=MarginUnloadTrigger(0.,face)
            first=earlier=None
            for p in stream(face):
                earlier=earlier or old.observe(p)
                event=d.observe(p)
                if event is not None:
                    if first is None: first=copy.deepcopy(event)
                    self.assertEqual(event,first)
            self.assertIsNotNone(first)
            self.assertGreaterEqual(first['host_time'],8.095)
            self.assertLess(earlier['host_time'],first['host_time'])
            self.assertEqual(set(d.persistence_proof),{'1','2','3'})

    def test_chatter_never_qualifies(self):
        d=PersistentUnloadTrigger(0.,'lower')
        for p in stream(chatter=True): self.assertIsNone(d.observe(p))

    def test_chatter_rejection_does_not_freeze_old_event(self):
        d=PersistentUnloadTrigger(0.,'lower');event=None
        for p in stream(chatter=True,resume=True):
            event=d.observe(p)
            if event:break
        self.assertIsNotNone(event)
        self.assertGreater(event['host_time'],8.16)

    def test_disabled_candidate_is_original_detector(self):
        d=PersistentUnloadTrigger(0.,'lower',enabled=False);old=MarginUnloadTrigger(0.,'lower')
        for p in stream(chatter=True): self.assertEqual(d.observe(p),old.observe(p))

    def test_inactive_history_and_original_expiry(self):
        for modifier in [lambda p: dataclasses.replace(p,target_active=False),
                         lambda p: dataclasses.replace(p,receive_time=p.receive_time+18,arrival_time=p.arrival_time+18)]:
            d=PersistentUnloadTrigger(0.,'lower')
            for p in stream(): self.assertIsNone(d.observe(modifier(p)))

    def test_gap_requires_new_contiguous_history(self):
        d=PersistentUnloadTrigger(0.,'lower');event=None
        for p in stream():
            if p.axis==2 and p.sequence==125:continue
            event=d.observe(p)
            if event:break
        self.assertIsNotNone(event)
        self.assertGreaterEqual(event['host_time'],8.147)

    def test_repeated_sample_rejected_before_long_cache_changes(self):
        d=PersistentUnloadTrigger(0.,'lower');p=next(iter(stream()));d.observe(p)
        before=copy.deepcopy(d.long_histories)
        with self.assertRaises(ValueError):d.observe(p)
        self.assertEqual(d.long_histories,before)

    def parent_event(self):
        d=PersistentUnloadTrigger(0.,'lower');rows=[]
        for p in stream():
            rows.append(p)
            event=d.observe(p)
            if event:return event,rows,d.persistence_proof
        self.fail('No parent event')

    def test_independent_delay_retains_parent_long_interval(self):
        event,rows,expected=self.parent_event()
        for delay in (0.,.001,.003):
            b=Binding(0.,'lower');self.assertIsNone(b.propose(event,event['host_time']))
            for p in rows:
                own=dataclasses.replace(p,arrival_time=p.arrival_time+delay)
                b.witness.observe(own)
                if own.arrival_time >= event['host_time']:b.tick(own.arrival_time)
            self.assertEqual(b.verified['motion_persistence'],expected)
            self.assertEqual(b.event_time,event['host_time'])

    def test_short_only_independent_history_rejected(self):
        event,rows,_=self.parent_event();w=Witness(0.,'lower')
        for p in rows:
            if p.receive_time==7.8 or p.receive_time>=event['host_time']-.050:w.observe(p)
        with self.assertRaisesRegex(ValueError,'100ms'):w.verify(event,event['host_time'])

    def test_independent_old_endpoint_reversal_rejected(self):
        event,rows,_=self.parent_event();w=Witness(0.,'lower')
        last_b=next(p.position for p in reversed(rows) if p.axis==2)
        for p in rows:
            if p.axis==2 and 8.<=p.receive_time<event['host_time']-.020:
                p=dataclasses.replace(p,position=last_b-POSITION_BIN)
            w.observe(p)
        with self.assertRaisesRegex(ValueError,'two inward'):w.verify(event,event['host_time'])

    def test_missing_long_proof_cannot_extend_original_deadline(self):
        event,_,_=self.parent_event();b=Binding(0.,'lower')
        self.assertIsNone(b.propose(event,event['host_time']))
        with self.assertRaises(ValueError):b.tick(event['host_time']+.0041)
        with self.assertRaises(ValueError):b.tick(event['host_time']+.005)


if __name__ == '__main__':
    unittest.main()
