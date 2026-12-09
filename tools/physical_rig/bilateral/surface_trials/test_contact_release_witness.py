import copy
from dataclasses import replace
import math
import unittest

from contact_release_trigger import MovingUnloadTrigger, Observation, POSITION_BIN
from contact_release_witness import MotionWitness, ReleaseBinding


def fixture(face='lower', delay=0):
    parent = MovingUnloadTrigger(100., face)
    packets = [Observation(2, 1, 101., 101.0001, parent.boundary, True, True)]
    event = None
    for j in range(12):
        for axis in (1, 2, 3):
            stamp = 118. + j * .002
            direction = parent.sign if axis in (1, 2) else -parent.sign
            q = (parent.boundary if axis == 2 else 0.) + direction * (3 + j / 3) * POSITION_BIN
            packets.append(Observation(axis, 100 + j, stamp, stamp + .0001 * axis, q, True, True))
    for packet in packets:
        event = parent.observe(packet)
        if event:
            break
    selected = [replace(p, arrival_time=p.arrival_time + delay) for p in packets if p.arrival_time <= event['host_time']]
    return selected, copy.deepcopy(event)


def witness(packets):
    proof = MotionWitness(100., 'lower')
    for packet in packets:
        proof.observe(packet)
    return proof


class WitnessTest(unittest.TestCase):
    def test_exact_independent_packets_and_both_faces(self):
        for face in ('lower', 'upper'):
            packets, event = fixture(face, .001)
            proof = MotionWitness(100., face)
            for packet in packets:
                proof.observe(packet)
            verified = proof.verify(event, event['host_time'] + .002)
            self.assertEqual(verified['event'], event)
            self.assertEqual(set(verified['packets']), {'1', '2', '3'})
            self.assertGreater(max(p['independent_last_arrival'] for p in verified['packets'].values()), event['host_time'])

    def test_missing_arriving_packet_is_pending_then_verified(self):
        packets, event = fixture(delay=.001)
        proof = witness(packets[:-1])
        self.assertIsNone(proof.verify(event, event['host_time'] + .002))
        proof.observe(packets[-1])
        self.assertIsNotNone(proof.verify(event, event['host_time'] + .002))

    def test_no_future_arrival_or_acquisition(self):
        packets, event = fixture(delay=.003)
        proof = witness(packets)
        with self.assertRaises(ValueError):
            proof.verify(event, event['host_time'] + .001)
        event['axes']['1']['latest_host_time'] = event['host_time'] + .001
        with self.assertRaises(ValueError):
            proof.verify(event, event['host_time'] + .003)

    def test_mismatched_motion_identity_timing_and_schema(self):
        packets, original = fixture()
        proof = witness(packets)
        mutations = [lambda e: e.update(extra=1), lambda e: e.update(host_time=math.nan),
                     lambda e: e.update(relative_time=0), lambda e: e.update(clearance_mrad=0),
                     lambda e: e['axes'].pop('2'), lambda e: e['axes']['1'].update(samples=True),
                     lambda e: e['axes']['1'].update(samples=65), lambda e: e['axes']['1'].update(delta_mrad=0),
                     lambda e: e['axes']['1'].update(last_age_ms=20), lambda e: e['axes']['1'].update(last_age_ms=0),
                     lambda e: e['axes']['1'].update(last_feedback_count=1),
                     lambda e: e['axes'][max(e['axes'], key=lambda a: e['axes'][a]['latest_host_time'])].update(latest_host_time=e['host_time'] - .00001)]
        for change in mutations:
            event = copy.deepcopy(original)
            change(event)
            with self.subTest(event=event), self.assertRaises(ValueError):
                proof.verify(event, original['host_time'] + .002)

    def test_inactive_static_wrong_direction_and_gapped_packets(self):
        packets, event = fixture()
        for mode in ('inactive', 'static', 'reverse', 'gap'):
            changed = []
            for packet in packets:
                if packet.axis == 1:
                    if mode == 'inactive': packet = replace(packet, target_active=False)
                    if mode == 'static': packet = replace(packet, position=0.)
                    if mode == 'reverse': packet = replace(packet, position=-packet.position)
                    if mode == 'gap' and packet.sequence == 103: continue
                changed.append(packet)
            with self.subTest(mode=mode), self.assertRaises(ValueError):
                witness(changed).verify(event, event['host_time'] + .002)

    def test_no_near_face_cannot_verify(self):
        packets, event = fixture()
        self.assertIsNone(witness(packets[1:]).verify(event, event['host_time'] + .002))

    def test_window_and_deadline(self):
        packets, event = fixture()
        proof = witness(packets)
        for now in (event['host_time'] - .0001, event['host_time'] + .0041, math.nan):
            with self.assertRaises(ValueError): proof.verify(event, now)
        self.assertIsNotNone(proof.verify(event, event['host_time'] + .004))


class BindingTest(unittest.TestCase):
    def setup_binding(self, complete=True):
        packets, event = fixture(delay=.001)
        binding = ReleaseBinding(100., 'lower')
        for packet in packets if complete else packets[:-1]:
            binding.witness.observe(packet)
        return binding, packets, event

    def test_transition_before_notification_resolves_without_renewal(self):
        binding, _, event = self.setup_binding()
        binding.transition(event['host_time'] + .001)
        first = binding.first_transition
        binding.transition(event['host_time'] + .0015)
        self.assertEqual(binding.first_transition, first)
        self.assertIsNotNone(binding.propose(event, event['host_time'] + .002))
        self.assertEqual(binding.plan_end, event['host_time'])
        self.assertIsNotNone(binding.tick(event['host_time'] + 5))

    def test_proposal_before_packet_resolves_when_packet_arrives(self):
        binding, packets, event = self.setup_binding(False)
        self.assertIsNone(binding.propose(event, event['host_time'] + .001))
        binding.witness.observe(packets[-1])
        self.assertIsNotNone(binding.tick(event['host_time'] + .002))

    def test_missing_packet_deadline_latches_failure(self):
        binding, packets, event = self.setup_binding(False)
        binding.propose(event, event['host_time'] + .001)
        with self.assertRaises(ValueError): binding.tick(event['host_time'] + .0041)
        binding.witness.observe(packets[-1])
        with self.assertRaises(ValueError): binding.tick(event['host_time'] + .005)
        self.assertIsNone(binding.verified)

    def test_missing_event_after_transition_and_terminal_bound(self):
        for now in (118.0041, 125.9):
            binding = ReleaseBinding(100., 'lower')
            binding.transition(118.)
            with self.assertRaises(ValueError): binding.tick(now)
        with self.assertRaises(ValueError): ReleaseBinding(100., 'lower').tick(125.9)

    def test_event_after_transition_is_rejected(self):
        binding, _, event = self.setup_binding()
        binding.transition(event['host_time'] - .0001)
        with self.assertRaises(ValueError): binding.propose(event, event['host_time'] + .002)

    def test_repeated_event_and_clock_regression_fail(self):
        for mode in ('repeat', 'regression', 'late_transition'):
            binding, _, event = self.setup_binding()
            binding.propose(event, event['host_time'] + .002)
            with self.assertRaises(ValueError):
                if mode == 'repeat': binding.propose(event, event['host_time'] + .003)
                elif mode == 'regression': binding.tick(event['host_time'] + .001)
                else: binding.transition(event['host_time'] + .005)

    def test_early_transition_fails(self):
        with self.assertRaises(ValueError): ReleaseBinding(100., 'lower').transition(107.999)


if __name__ == '__main__':
    unittest.main()
