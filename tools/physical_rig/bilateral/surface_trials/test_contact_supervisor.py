"""Exact adapted callbacks and full feedback-limit path, with synthetic inputs.

Prepared startup is installed explicitly. No ROS, plant or full start/stop
qualification is claimed. The independently tested OffProof remains separate.
"""
import ast
import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest


DIRECTORY = Path(sys.argv.pop(1))
FROZEN = Path(sys.argv.pop(1))
for line in (DIRECTORY / 'SOURCE-SHA256.txt').read_text().splitlines():
    digest, relative = line.split('  ', 1)
    assert hashlib.sha256((DIRECTORY / relative).read_bytes()).hexdigest() == digest
sys.path.insert(0, str(DIRECTORY))


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


M = module('moving_monitor_under_test', DIRECTORY / 'monitor/stop_monitor.DRAFT.py')
P = module('moving_parent_under_test', DIRECTORY / 'parent_runner.DRAFT.py')
saved_args = list(sys.argv)
sys.argv.insert(1, str(FROZEN))
F = module('moving_prepared_fixture', Path(__file__).with_name('test_contact_c_proof.py'))
sys.argv[:] = saved_args
F.Proof = M.C26Proof
from contact_release_trigger import MovingUnloadTrigger
from dataclasses import replace


def packets():
    values, _ = F.fixture()
    detector = MovingUnloadTrigger(100., 'lower')
    result = []
    for p in values:
        if p.axis == 2 and p.sequence == 1:
            # Match the full monitor's continuous packet counter; the pure
            # detector fixture alone intentionally permits history rebuilds.
            p = replace(p, sequence=99)
        p = replace(p, position=p.position + (8. if p.axis == 1 else F.CQ if p.axis == 3 else 0.))
        event = detector.observe(p)
        result.append(p)
        if event:
            return result, event
    raise AssertionError('No synthetic moving event')


def feedback(p):
    return dict(motor_id=p.axis, feedback_count=p.sequence, receive_time=p.receive_time,
        position=p.position, absolute_position=p.position, native_position=p.position,
        absolute_position_valid=p.absolute_valid, velocity=0., torque=0., target_active=p.target_active,
        applied_target_sequence=p.sequence+3, mos_temperature=25, rotor_temperature=26)


def monitor():
    config = json.loads((FROZEN.parent / 'local-inputs/AB-shelfK500-contact26-342/MONITOR-CONFIG.json').read_text())
    config.update(protocol=M.PROTOCOL, limits=dict(M.LIMITS), release_face='lower',
                  controller_source=F.AB, c_source=F.CS)
    origins = {1: 8., 2: -334.6786850441074, 3: F.CQ}
    for row in config['axes']:
        axis = row['identity']['motor_id']
        row.update(identity=F.identity(axis), origin=origins[axis], origin_receive_time=95., origin_feedback_count=0)
    config['native_entry'] = {str(a): dict(position=origins[a], tolerance=.0003) for a in (1, 3)}
    result = M.Monitor(config, 96.)
    result.c26 = F.running()
    result.ready = True
    result.armed_at = 99.974
    result.begin_at = result.active_since = 100.
    result.active_event_emitted = True
    result.applied_sequence = {a: 3 for a in (1, 2, 3)}
    return result


class SupervisorTest(unittest.TestCase):
    def test_exact_monitor_parent_message_binds_or_rejects_event(self):
        for mode in ('valid', 'schema', 'fence', 'motion', 'late', 'duplicate'):
            proof = F.running()
            event, _ = F.motion(proof)
            end = event['host_time']
            for axis in (1, 3):
                native = F.native(axis, end-.001)
                native.update(observation_id=2, completed_count=2)
                proof.native(axis, native, end)
            proxy = NS(c26=proof, terminal=None, failure=None, begin_at=100., sequence=-1,
                       ping=100., arm_rejection=None)
            def stop(reason, now):
                proxy.terminal = now
                proxy.failure = reason
            proxy.stop = stop
            # The exact c_evidence adapter converts a passive-proof failure
            # into the monitor's STOP latch; unrelated tick gates are separate.
            proxy.tick = lambda now: M.Monitor.c_evidence(proxy, 'tick', now)
            message = dict(type='C_RELEASE', seq=0, sent_time=end+.001,
                           phase_sent=end, metadata=copy.deepcopy(event))
            now = end+.001
            if mode == 'schema': message['extra'] = True
            if mode == 'fence': message['phase_sent'] += .0001
            if mode == 'motion': message['metadata']['axes']['2']['delta_mrad'] = 0.
            if mode == 'late': now = end+.0041
            M.Monitor.parent(proxy, message, now)
            if mode in ('valid', 'duplicate'):
                self.assertIsNone(proxy.failure)
                self.assertIsNotNone(proof.binding.verified)
                if mode == 'duplicate':
                    message.update(seq=1, sent_time=end+.002)
                    M.Monitor.parent(proxy, message, end+.002)
                    self.assertIsNotNone(proxy.failure)
            else:
                self.assertIsNotNone(proxy.failure, mode)
                self.assertIsNotNone(proxy.terminal, mode)

    def test_exact_parent_callback_dispatches_once_before_notification(self):
        clock, calls = [100.], []
        proof = F.running()
        env = dict(vars(P), time=NS(monotonic=lambda: clock[0]), main_count=[0], received={}, feedback={},
            off=P.OffProof({a: F.identity(a) for a in (1, 2, 3)}, 96.), cproof=proof, terminal=None,
            moving_release_event=[None], result={}, passive_errors=[], signaled=[None],
            rclpy=NS(ok=lambda: True), trial_boot=100., process_boot=96.,
            producer=NS(send=lambda data: calls.append(('producer', data))),
            monitor_send=lambda kind, **values: calls.append(('monitor', kind, values)),
            event=lambda kind, **values: calls.append(('journal', kind, values)))
        tree = ast.parse((DIRECTORY / 'parent_runner.DRAFT.py').read_text())
        functions = [next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)
                     for name in ('native_failure', 'receive')]
        exec(compile(ast.Module(body=functions, type_ignores=[]), '<exact-parent-callbacks>', 'exec'), env)
        samples, expected = packets()
        for p in samples:
            clock[0] = p.arrival_time
            env['receive']('feedback', p.axis, NS(**feedback(p)))
        self.assertEqual([call[0] for call in calls], ['producer', 'monitor', 'journal'])
        self.assertEqual(float(calls[0][1].split()[1]), expected['host_time'])
        self.assertEqual(calls[1][1], 'C_RELEASE')
        self.assertEqual(calls[1][2]['metadata'], expected)
        self.assertIsNotNone(proof.binding.verified)
        last = samples[-1]
        later = replace(last, sequence=last.sequence+1, receive_time=last.receive_time+.002, arrival_time=last.arrival_time+.002)
        clock[0] = later.arrival_time
        env['receive']('feedback', later.axis, NS(**feedback(later)))
        self.assertEqual(len(calls), 3)
        self.assertFalse(P.ACTUAL_SELECTED)

    def test_full_monitor_feedback_limits_remain_before_motion_witness(self):
        good = monitor()
        samples, expected = packets()
        for p in samples:
            actual = M.decode_mit(list(bytes.fromhex(F.first_raw())), F.identity(3)) if p.axis == 3 else (0., 0., 0., 1., 0.)
            good.wire[p.axis].append((p.receive_time-.001, actual))
            good.feedback(p.axis, feedback(p), p.arrival_time)
        self.assertIsNone(good.failure)
        self.assertIsNotNone(good.c26.bind_release(expected, expected['host_time']))
        for mode in ('speed', 'reported_torque', 'travel', 'native_torque', 'sequence_gap'):
            trial = copy.deepcopy(good)
            axis = 3
            previous = trial.feedbacks[axis]
            row = dict(previous, receive_time=expected['host_time']+.002,
                       feedback_count=previous['feedback_count']+1,
                       applied_target_sequence=previous['applied_target_sequence']+1)
            if mode == 'speed': row['velocity'] = .5001
            elif mode == 'reported_torque': row['torque'] = .8001
            elif mode == 'travel': row.update(position=F.CQ+.0501, native_position=F.CQ+.0501)
            elif mode == 'native_torque': row.update(position=F.CQ+.049, native_position=F.CQ+.049)
            else: row['feedback_count'] += 1
            trial.feedback(axis, row, row['receive_time']+.0001)
            self.assertIsNotNone(trial.failure, mode)
            self.assertIsNotNone(trial.terminal, mode)

    def test_variable_boundary_retains_sampled_wire_proof(self):
        for event_last in (False, True):
            proof = F.running()
            event, _ = F.motion(proof)
            end = event['host_time']
            chronology = M.FinalSampleChronology(F.identity(3))
            if not event_last: proof.bind_release(event, end)
            proof.control_request(3, F.request(end, end+.0003), end+.0003)
            proof.control_reply(3, F.reply(), end+.0005)
            qcode, vcode, tcode = F.BASE.FIRST_CODES[0], 2047, 2047
            data = [0x13, qcode >> 8, qcode & 255, vcode >> 4,
                    ((vcode & 15) << 4) | (tcode >> 8), tcode & 255, 25, 26]
            rx = round((end-.0015)*1e9)*1e-9
            raw = dict(can_id=0, received_steady=round(rx*1e9), length=8, data=data,
                       fd=False, error=False, extended=False, rtr=False)
            chronology.record_rx(raw, end+.0004)
            chronology.record_tx(F.frame(rx-.001, F.first_raw()), rx-.0009)
            row = dict(motor_id=3, feedback_count=1000, receive_time=rx, target_active=False,
                       applied_target_sequence=0, native_position=-12.5+qcode*25/65535,
                       velocity=-50+vcode*100/4095, torque=-10+tcode*20/4095,
                       mos_temperature=25, rotor_temperature=26)
            self.assertEqual(chronology.accept(proof, row, end+.0006, 200), 'pending')
            zero = F.frame(end+.0007, F.BASE.ZERO)
            chronology.record_tx(zero, end+.0008)
            proof.wire(zero, end+.0008)
            if event_last: proof.bind_release(event, end+.001)
            self.assertEqual(chronology.resolve(proof, end+.001), 'confirmed')
            self.assertIsNotNone(chronology.rows[0]['evidence'])

    def test_unbound_postevent_sample_cannot_be_reclassified_as_pre_event(self):
        proof = F.running()
        event, _ = F.motion(proof)
        end = event['host_time']
        proof.control_request(3, F.request(end, end+.0003), end+.0003)
        chronology = M.FinalSampleChronology(F.identity(3))
        row = dict(motor_id=3, feedback_count=1000, receive_time=end+.0001,
                   target_active=False, applied_target_sequence=0)
        self.assertEqual(chronology.accept(proof, row, end+.0006, 200), 'pending')
        proof.bind_release(event, end+.001)
        self.assertEqual(chronology.resolve(proof, end+.004), 'stop')

    def test_chronology_pending_remains_limited_to_two_consecutive_samples(self):
        for mode in ('third', 'gap', 'time_regression'):
            proof = F.running()
            event, _ = F.motion(proof)
            end = event['host_time']
            proof.control_request(3, F.request(end, end+.0003), end+.0003)
            chronology = M.FinalSampleChronology(F.identity(3))
            row = dict(motor_id=3, feedback_count=1000, receive_time=end-.0015,
                       target_active=False, applied_target_sequence=0)
            self.assertEqual(chronology.accept(proof, row, end+.0006, 200), 'pending')
            second = dict(row, feedback_count=1001, receive_time=end-.0005)
            if mode == 'gap': second['feedback_count'] += 1
            if mode == 'time_regression': second['receive_time'] = row['receive_time']
            status = chronology.accept(proof, second, end+.0007, 200)
            if mode == 'third':
                self.assertEqual(status, 'pending')
                status = chronology.accept(proof, dict(second, feedback_count=1002, receive_time=end-.0001), end+.0008, 200)
            self.assertEqual(status, 'stop')


if __name__ == '__main__':
    unittest.main()
