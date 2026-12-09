"""Interior motion, immutable binding, and endpoint containment checks."""
import copy
import dataclasses
import unittest

import contact_release_witness as base
from contact_release_trigger import MovingUnloadTrigger, Observation, POSITION_BIN
from contact_release_margin import MarginUnloadTrigger, derive_witness

Witness,Binding=derive_witness(base)


def packets(face='lower',early_only=False):
    direction=1 if face=='lower' else -1
    boundary=-334.6786850441074 if face=='lower' else -328.99126610741183
    yield Observation(2,99,7.,7.,boundary,True,True)
    for i in range(16):
        t=8.+i*.002
        for axis in (1,2,3):
            movement=(float(i>0) if early_only else i/3)*POSITION_BIN
            q=(boundary+direction*3*POSITION_BIN if axis==2 else 5.)
            q+=direction*(1 if axis!=3 else -1)*movement
            yield Observation(axis,100+i,t,t+.0002,q,True,True)


class MarginTests(unittest.TestCase):
    def test_original_edge_only_event_rejected_by_detector_and_observer(self):
        original=MovingUnloadTrigger(0.,'lower');detector=MarginUnloadTrigger(0.,'lower');witness=Witness(0.,'lower')
        event=None
        for p in packets(early_only=True):
            old=original.observe(p);self.assertIsNone(detector.observe(p));witness.observe(p)
            if old and event is None:
                event=old
                with self.assertRaisesRegex(ValueError,'margin'):witness.verify(event,event['host_time'])
        self.assertIsNotNone(event)

    def test_signed_pair_inside_every_allowed_zero_window_on_both_faces(self):
        for face in ('lower','upper'):
            witness=Witness(0.,face);event=None
            for p in packets(face):
                event=witness.observe(p)
                if event:break
            self.assertIsNotNone(event)
            proof=witness.verify(event,event['host_time'])
            for pair in proof['motion_margin'].values():
                for microseconds in range(0,4001):
                    zero=event['host_time']+microseconds/1e6
                    self.assertLess(zero-.020,pair['first_receive_time'])
                    self.assertLess(pair['last_receive_time'],zero)
            # New independent packets cannot move a previously bound event.
            frozen=copy.deepcopy(event)
            for p in packets(face):
                if p.arrival_time>event['host_time']:self.assertEqual(witness.observe(p),frozen)

    def test_independent_delay_does_not_replace_parent_clock(self):
        parent=MarginUnloadTrigger(0.,'lower');stream=list(packets());event=None
        for p in stream:
            event=parent.observe(p)
            if event:break
        for delay in (.001,.003):
            binding=Binding(0.,'lower')
            # Propose before the independent observer has the packets.
            self.assertIsNone(binding.propose(event,event['host_time']))
            for p in stream:
                own=dataclasses.replace(p,arrival_time=p.arrival_time+delay)
                if own.arrival_time>event['host_time']+.004:break
                binding.witness.observe(own)
                if own.arrival_time>=event['host_time']:
                    binding.tick(own.arrival_time)
                if binding.verified:break
            self.assertIsNotNone(binding.verified)
            self.assertEqual(binding.event_time,event['host_time'])
            with self.assertRaises(ValueError):binding.propose(event,binding.last_clock)

    def test_missing_margin_cannot_be_recovered_after_deadline(self):
        parent=MarginUnloadTrigger(0.,'lower');event=None
        for p in packets():
            event=parent.observe(p)
            if event:break
        binding=Binding(0.,'lower');self.assertIsNone(binding.propose(event,event['host_time']))
        with self.assertRaises(ValueError):binding.tick(event['host_time']+.0041)
        with self.assertRaises(ValueError):binding.tick(event['host_time']+.005)


if __name__=='__main__':unittest.main()
