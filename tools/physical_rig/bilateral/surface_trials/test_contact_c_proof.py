"""Pure event/zero/FD tests against the frozen342 passive preparation helper.

Synthetic messages, no ROS or plant. These isolate evidence transitions; full
monitor, physical model and hardware admission remain separate requirements.
"""
import copy
from dataclasses import replace
import hashlib
import importlib.util
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import patch

from contact_c_proof import derive
from contact_release_trigger import MovingUnloadTrigger
from test_contact_release_witness import fixture


def load(name, path, expected):
    assert hashlib.sha256(path.read_bytes()).hexdigest() == expected
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


DIRECTORY = Path(sys.argv.pop(1))
TRIAL = load('contact_event_trial', DIRECTORY / 'trial_contract.py', '986bafb44e4b134719ac4cf625323bcd380c8d30e20be8fe5f87ea55963d1610')
with patch.dict(sys.modules, {'trial_contract': TRIAL}):
    BASE = load('contact_event_base', DIRECTORY / 'c26_contract.py', '4b023866f8ea8f00b660e6c10e108ec26993b07dd1481bf0c8f259f5c7fa8ef7')
Proof = derive(BASE)
AB, CS = 'bilateral_test', 'identify_contact_test'
CQ = struct.unpack('<f', struct.pack('<f', BASE.FIRST['position']))[0]


def identity(axis):
    return dict(motor_id=axis, master_id=0, mode=1, simulated=False, direction=1.,
                software_offset=0., pmax=12.5, vmax=50., tmax=10.)


def first_raw():
    p, v, kp, kd, torque = BASE.FIRST_CODES
    return bytes([p >> 8, p & 255, v >> 4, ((v & 15) << 4) | (kp >> 8), kp & 255,
                  kd >> 4, ((kd & 15) << 4) | (torque >> 8), torque & 255]).hex()


def frame(stamp, raw):
    return dict(can_id=3, received_steady=round(stamp * 1e9), length=8, data=list(bytes.fromhex(raw)),
                fd=False, error=False, extended=False, rtr=False)


def state(axis, now, enabled=False, neutral=False):
    return dict(identity(axis), phase=2 if enabled else 0, status=int(enabled),
        output_inhibited=not enabled or neutral, error=BASE.NEUTRAL_MARKER if neutral else '',
        host_fault=0, device_fault=0, active_source=CS if enabled and not neutral else '',
        target_active=enabled and not neutral, accepted_target_sequence=3, applied_target_sequence=3,
        velocity=0., feedback_receive_time=now, feedback_fresh=True, active_target=dict(BASE.FIRST))


def native(axis, now):
    q = 8. if axis == 1 else CQ
    ns = round(now * 1e9)
    return dict(state=1, valid=True, session_locked=False, device_sample_time_known=False, message='',
        source_id=AB if axis == 1 else CS, motor_id=axis, task_id=0, observation_id=1,
        observation_epoch=1, bus_epoch=7, profile='j4310_v12', direction=1., software_offset=0.,
        mapping_p=12.5, mapping_v=50., mapping_t=10., raw_value=struct.unpack('<I', struct.pack('<f', q))[0],
        native_position=q, requested_steady=ns-2_000_000, tx_steady=ns-1_000_000, rx_steady=ns,
        completed_steady=ns+500_000, missed_slots=0, completed_count=1)


def running():
    proof = Proof(AB, CS, {a: identity(a) for a in (1, 2, 3)}, 7, 96.,
                  {1: dict(position=8., tolerance=.0003), 3: dict(position=CQ, tolerance=.0003)}, release_face='lower')
    proof.state(1, state(1, 96.), 96.)
    proof.state(3, state(3, 96.), 96.)
    metadata = {}
    for sequence, name in ((1, 'PROBED'), (2, 'CHECKED')):
        header = dict(stamp=dict(sec=97, nanosec=sequence*1_000_000))
        proof.target(3, dict(header=header, client_id=CS, request_id=sequence, sequence=sequence,
            valid_for=.05, hold_until_lease_expiry=False, token='', target=dict(BASE.FIRST)), 97.+sequence*.002)
        proof.target_reply(3, dict(client_id=CS, request_id=sequence, target_sequence=sequence,
            success=False, message='target requires confirmed enabled motor and matching mode'), 97.001+sequence*.002)
        metadata['probe' if sequence == 1 else 'check'] = dict(type=name, client_id=CS, valid_for=.05,
            axes={'3': dict(last_sequence=sequence, request_id=sequence, probe_count=sequence,
                            stamp_sec=97, stamp_nanosec=sequence*1_000_000)})
    proof.milestone('C_DISCOVERY', 97.006, metadata)
    proof.milestone('C_ENABLE', 99.970)
    proof.wire(frame(99.971, BASE.ZERO), 99.9711)
    proof.wire(frame(99.972, 'fffffffffffffffc'), 99.9721)
    proof.wire(frame(99.973, BASE.ZERO), 99.9731)
    proof.milestone('C_ARM', 99.974)
    proof.target(3, dict(header=dict(stamp=dict(sec=99, nanosec=977_000_000)), client_id=CS,
        request_id=3, sequence=3, valid_for=.05, hold_until_lease_expiry=False, token='', target=dict(BASE.FIRST)), 99.977)
    proof.target_reply(3, dict(client_id=CS, request_id=3, target_sequence=3, success=True, message=''), 99.978)
    proof.wire(frame(99.979, first_raw()), 99.9791)
    proof.state(3, state(3, 99.980, True), 99.980)
    for axis in (1, 3):
        proof.native(axis, native(axis, 99.980), 99.981)
    assert proof.preparation(99.982) is not None, proof.failure
    assert proof.zero_candidate is None and proof.neutral_first is None
    proof.milestone('C_START', 99.983, dict(started=100., armed=99.975, observed=100.001))
    return proof


def motion(proof, omit_last=False):
    packets, _ = fixture()
    detector = MovingUnloadTrigger(100., 'lower')
    event = None
    transformed = []
    for p in packets:
        p = replace(p, position=p.position + (8. if p.axis == 1 else CQ if p.axis == 3 else 0.))
        event = detector.observe(p)
        transformed.append(p)
        if event:
            break
    for p in transformed[:-1] if omit_last else transformed:
        proof.observe_feedback(p.axis, dict(feedback_count=p.sequence, receive_time=p.receive_time,
            position=p.position, absolute_position_valid=p.absolute_valid, target_active=p.target_active), p.arrival_time)
    assert proof.failure is None, proof.failure
    return event, transformed[-1]


def request(end, observed):
    source_stamp = 200_000_000_000
    return dict(client_id=CS, request_id=1 << 62, kind=2, operation=10, valid_for=.05,
                source_stamp_ns=source_stamp, source_now_ns=source_stamp + round((observed-end-.0001)*1e9))


def reply():
    return dict(client_id=CS, request_id=1 << 62, kind=2, success=True,
                source_stamp_ns=200_000_200_000, operation_id=1 << 62)


def withdrawn(order='event_first', omit=None):
    proof = running()
    event, _ = motion(proof)
    end = event['host_time']
    if order == 'event_first': proof.bind_release(event, end)
    if omit != 'request': proof.control_request(3, request(end, end+.0003), end+.0003)
    if omit != 'reply': proof.control_reply(3, reply(), end+.0005)
    if omit != 'zero': proof.wire(frame(end+.0007, BASE.ZERO), end+.0008)
    if order == 'event_last': proof.bind_release(event, end+.001)
    proof.state(3, state(3, end+.0011, True, True), end+.0011)
    return proof, end


class EventProofTest(unittest.TestCase):
    def test_delayed_preparation_zero_is_not_release_evidence(self):
        proof = running()
        proof.wire(frame(99.9785, BASE.ZERO), 100.0015)
        self.assertIsNone(proof.failure)
        self.assertIsNone(proof.zero_candidate)
        self.assertIsNone(proof.neutral_first)
        self.assertIsNone(proof.binding.first_transition)

    def test_zero_at_start_requires_moving_event(self):
        proof = running()
        proof.wire(frame(100., BASE.ZERO), 100.0001)
        self.assertIsNotNone(proof.zero_candidate)
        self.assertIsNone(proof.withdrawal_confirmed)
        with self.assertRaises(RuntimeError): proof.tick(100.005)

    def test_preparation_raw_guards_still_apply(self):
        for raw in (BASE.ZERO, 'fffffffffffffffc', 'fffffffffffffffd', 'fffffffffffffffe'):
            proof = Proof(AB, CS, {a: identity(a) for a in (1, 2, 3)}, 7, 96.,
                {1: dict(position=8., tolerance=.0003), 3: dict(position=CQ, tolerance=.0003)}, release_face='lower')
            proof.wire(frame(97., raw), 97.001)
            self.assertIsNotNone(proof.failure, raw)
        proof = running()
        proof.wire(frame(100.003, BASE.ZERO), 100.002)
        self.assertIn('Future', proof.failure)

    def test_event_before_and_after_driver_evidence(self):
        for order in ('event_first', 'event_last'):
            proof, end = withdrawn(order)
            self.assertIsNone(proof.failure)
            self.assertIsNotNone(proof.withdrawal_confirmed)
            self.assertTrue(proof.neutral_proved(end+.002))
            proof.tick(end+.0041)
            self.assertFalse(proof.fd_due(proof.neutral_first+.099))
            proof.state(3, state(3, end+.100, True, True), end+.100)
            self.assertTrue(proof.fd_due(proof.neutral_first+.100))

    def test_missing_evidence_does_not_become_success(self):
        for missing in ('request', 'reply', 'zero'):
            proof, end = withdrawn(omit=missing)
            self.assertIsNone(proof.withdrawal_confirmed)
            self.assertFalse(proof.fd_due(end+.103))
            with self.assertRaises(RuntimeError): proof.tick(end+.0041)

    def test_no_event_notification_fails_and_cannot_disable(self):
        proof = running()
        event, _ = motion(proof)
        end = event['host_time']
        proof.control_request(3, request(end, end+.0003), end+.0003)
        self.assertTrue(proof.awaiting_release_binding(end+.001))
        with self.assertRaises(RuntimeError): proof.tick(end+.0044)
        with self.assertRaises(ValueError): proof.milestone('C_FD', end+.11)

    def test_zero_before_event_and_nonzero_after_zero_fail(self):
        proof = running()
        event, _ = motion(proof)
        end = event['host_time']
        proof.wire(frame(end-.0001, BASE.ZERO), end+.0001)
        with self.assertRaises(ValueError): proof.bind_release(event, end+.0002)
        proof, end = withdrawn()
        proof.wire(frame(end+.002, first_raw()), end+.0021)
        self.assertIn('Nonzero', proof.failure)

    def test_bad_source_publication_and_late_ack_fail(self):
        for mode in ('old_publication', 'late_ack', 'bad_clock', 'rejected_ack'):
            proof = running()
            event, _ = motion(proof)
            end = event['host_time']
            proof.bind_release(event, end)
            req = request(end, end+.0003)
            if mode == 'old_publication': req['source_now_ns'] += 2_000_000
            if mode == 'bad_clock': req['source_now_ns'] = True
            proof.control_request(3, req, end+.0003)
            ack = reply()
            if mode == 'rejected_ack': ack['success'] = False
            proof.control_reply(3, ack, end+(.0041 if mode == 'late_ack' else .0005))
            proof.wire(frame(end+.0007, BASE.ZERO), end+(.0042 if mode == 'late_ack' else .0008))
            self.assertIsNotNone(proof.failure, mode)
            self.assertIsNone(proof.withdrawal_confirmed)

    def test_fd_zero_hold_cap_and_reply_deadline(self):
        proof, end = withdrawn()
        with self.assertRaises(ValueError): proof.milestone('C_FD', proof.neutral_first+.0999)
        proof.state(3, state(3, end+.100, True, True), end+.100)
        fence = proof.neutral_first+.100
        proof.milestone('C_FD', fence)
        fd = dict(client_id=CS, kind=2, operation=2, request_id=(1 << 62)+1)
        proof.control_request(3, fd, fence+.001)
        proof.wire(frame(fence+.002, 'fffffffffffffffd'), fence+.0021)
        proof.control_reply(3, dict(client_id=CS, kind=2, request_id=fd['request_id'], success=True), fence+.003)
        proof.tick(end+.2)
        self.assertIsNone(proof.failure)
        self.assertIsNotNone(proof.fd_wire)
        self.assertIsNotNone(proof.fd_reply)
        proof.control_reply(3, dict(client_id=CS, kind=2, request_id=fd['request_id'], success=True), end+.21)
        self.assertIn('Late C FD reply', proof.failure)
        no_fd, end = withdrawn()
        with self.assertRaises(RuntimeError): no_fd.tick(end+.1901)

    def test_coverage_ends_at_event_and_keeps_count_gap_checks(self):
        proof, end = withdrawn()
        samples = [100 + j / 125 for j in range(3250)]
        proof.native_rows = {axis: list(samples) for axis in (1, 3)}
        result = proof.coverage()
        self.assertTrue(result['qualified'])
        self.assertEqual(result['axes']['1']['windows'][-1]['end'], end-100)
        self.assertEqual(len(result['axes']['1']['windows']), 4)
        bad = copy.deepcopy(proof)
        bad.native_rows[1] = [t for i, t in enumerate(samples) if i not in {137, 138}]
        self.assertFalse(bad.coverage()['qualified'])
        bad = copy.deepcopy(proof)
        bad.native_rows[1] = [t for i, t in enumerate(samples) if i not in {5, 20, 35, 50, 65, 80, 95}]
        self.assertFalse(bad.coverage()['qualified'])

    def test_newer_callback_does_not_invalidate_earlier_fd_fence(self):
        proof, end = withdrawn()
        fence = proof.neutral_first + .100
        proof.state(3, state(3, fence-.001, True, True), fence-.001)
        proof.state(3, state(3, fence+.0002, True, True), fence+.0002)
        self.assertFalse(proof.neutral_proved(fence))
        proof.milestone('C_FD', fence)
        self.assertEqual(proof.fd_fence, fence)

    def test_future_neutral_cannot_supply_stale_fence_evidence(self):
        proof, end = withdrawn()
        fence = end + .110
        proof.state(3, state(3, fence+.0002, True, True), fence+.0002)
        with self.assertRaises(ValueError): proof.milestone('C_FD', fence)

    def test_latest_pre_fence_non_neutral_cannot_fall_back(self):
        proof, end = withdrawn()
        fence = proof.neutral_first + .100
        proof.state(3, state(3, fence-.002, True, True), fence-.002)
        proof.state(3, state(3, fence-.001, True, False), fence-.001)
        proof.state(3, state(3, fence+.0002, True, True), fence+.0002)
        with self.assertRaises(ValueError): proof.milestone('C_FD', fence)

    def test_state_callback_regression_latches_failure(self):
        proof, end = withdrawn()
        proof.state(3, state(3, end+.002, True, True), end+.002)
        proof.state(3, state(3, end+.0015, True, True), end+.0015)
        self.assertIsNotNone(proof.failure)
        with self.assertRaises(ValueError): proof.milestone('C_FD', proof.neutral_first+.100)

    def test_current_native_freshness_is_not_exempt_before_release(self):
        proof = running()
        with self.assertRaises(RuntimeError): proof.tick(100.01)
        self.assertEqual(proof.failure, 'Active native80 feedback stale')


if __name__ == '__main__':
    unittest.main()
