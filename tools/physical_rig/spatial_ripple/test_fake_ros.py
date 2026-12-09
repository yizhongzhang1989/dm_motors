#!/usr/bin/env python3
"""Exercise the producer against an isolated in-process mock, never domain 0.

No motor driver, CAN device, or broker is launched. The mock publishes observation
messages and subscribes to targets; it cannot send physical traffic.
"""
import argparse
import bisect
import csv
import hashlib
import json
import math
import os
import signal
from pathlib import Path
import subprocess
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '215':
        raise RuntimeError('This mock test requires explicit isolated ROS_DOMAIN_ID=215')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from dm_motor_interfaces.msg import MotorState, MotorFeedback, MotorSetpoint, MotorRequest
    from can_bus.msg import Status
    root = Path(__file__).parent
    plan = root / 'base_plan.csv'
    config = root / 'frozen_config.json'
    config_sha = hashlib.sha256(config.read_bytes()).hexdigest()
    args.output.mkdir(parents=True, exist_ok=False)
    rows = list(csv.DictReader(plan.open()))
    times = [float(r['time']) for r in rows]
    rclpy.init()
    node = Node('spatial_mock_driver')
    state_pub = node.create_publisher(MotorState, '/motor_2/state', 1)
    feedback_pub = node.create_publisher(MotorFeedback, '/motor_2/feedback', QoSProfile(
        depth=4096, reliability=ReliabilityPolicy.RELIABLE))
    bus_pub = node.create_publisher(Status, '/can/main/status', 1)
    mutable = {}

    def target(msg):
        mutable['source'] = msg.client_id
        mutable['sequence'] = msg.sequence
        mutable['targets'].append((time.monotonic(), msg))

    def control(msg):
        mutable['requests'].append((time.monotonic(), msg))
        if msg.operation == MotorRequest.NEUTRAL and msg.client_id == mutable['source']:
            mutable['source'] = ''

    subscriptions = [node.create_subscription(MotorSetpoint, '/motor_2/target', target, 1),
                     node.create_subscription(MotorRequest, '/motor_2/control', control, 1)]
    count = 0
    report = []
    try:
        for case, mode, injected in [('shadow_complete', 'shadow', None),
                                     ('apply_stale', 'apply', 'stale'),
                                     ('epoch_change', 'shadow', 'epoch'),
                                     ('foreign_takeover', 'shadow', 'foreign'),
                                     ('apply_complete', 'apply', None),
                                     ('tail_loop_gap', 'shadow', 'tail_gap'),
                                     ('feedback_invalid', 'shadow', 'absolute_invalid')]:
            out = args.output / case
            out.mkdir()
            mutable.update(source='', sequence=0, targets=[], requests=[])
            enabled = False
            epoch = 41
            source = 'mock_' + case
            identity = dict(schema=1, created=time.monotonic(), source=source, epoch=epoch,
                backend='mock', port='no-hardware', can_bitrate=1000000, can_fd=False,
                mapping=dict(motor_id=2, master_id=18, mode=1, direction=1., simulated=False,
                    software_offset=0., pmax=12.5, vmax=50., tmax=10.),
                plan_sha256=hashlib.sha256(plan.read_bytes()).hexdigest())
            identity_path = out / 'identity.json'
            identity_path.write_text(json.dumps(identity))
            identity_sha = hashlib.sha256(identity_path.read_bytes()).hexdigest()
            command = [str(args.binary), '--plan', str(plan), '--client', source,
                '--commands', str(out / 'commands.jsonl'), '--summary', str(out / 'summary.json'),
                '--ripple-config', str(config), '--ripple-config-sha', config_sha,
                '--session-identity', str(identity_path), '--session-identity-sha', identity_sha,
                '--mode', mode]
            with (out / 'stderr.log').open('wb') as errors:
                process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                    stderr=errors)
                os.set_blocking(process.stdout.fileno(), False)
                buffer = b''
                messages = []
                started = None
                done = None
                arm_sent = go_sent = False
                last_feedback = 0
                suspended_at = None
                resumed = False
                last_state = 0
                deadline = time.monotonic() + 30
                last_rx = time.monotonic()
                while time.monotonic() < deadline:
                    now = time.monotonic()
                    elapsed = now - started if started else 0
                    inject = injected and started and elapsed > (15.09 if injected == 'tail_gap' else 1.25)
                    if inject and injected == 'tail_gap' and suspended_at is None:
                        os.kill(process.pid, signal.SIGSTOP)
                        suspended_at = now
                    if suspended_at and not resumed and now - suspended_at >= .018:
                        os.kill(process.pid, signal.SIGCONT)
                        resumed = True
                    if now - last_feedback >= .0018 and not (inject and injected == 'stale'):
                        count += 1
                        last_rx = now
                        m = MotorFeedback(motor_id=2, feedback_count=count, receive_time=now,
                            position=-327. + (-.29 * elapsed if started else 0.),
                            velocity=-.29 if started else 0.,
                            absolute_position=-327. + (-.29 * elapsed if started else 0.),
                            absolute_position_valid=not (inject and injected == 'absolute_invalid'),
                            applied_target_sequence=mutable['sequence'])
                        feedback_pub.publish(m)
                        last_feedback = now
                    if now - last_state >= .010:
                        s = MotorState(motor_id=2, master_id=18, mode=1, direction=1.,
                            simulated=False, software_offset=0., pmax=12.5, vmax=50., tmax=10.,
                            ready=True, feedback_fresh=True, absolute_position_valid=True,
                            feedback_receive_time=last_rx, phase=2 if enabled else 0,
                            status=1 if enabled else 0, active_source=mutable['source'],
                            output_inhibited=not bool(mutable['source']),
                            applied_target_sequence=mutable['sequence'])
                        if inject and injected == 'foreign':
                            s.active_source = 'foreign'
                        state_pub.publish(s)
                        bus_pub.publish(Status(epoch=epoch + (1 if inject and injected == 'epoch' else 0),
                            backend='mock', port='no-hardware', can_bitrate=1000000,
                            can_fd=False, ready=True, endpoint_ready=True))
                        last_state = now
                    rclpy.spin_once(node, timeout_sec=.0002)
                    try:
                        buffer += os.read(process.stdout.fileno(), 65536)
                    except BlockingIOError:
                        pass
                    while b'\n' in buffer:
                        line, buffer = buffer.split(b'\n', 1)
                        m = json.loads(line)
                        messages.append(m)
                        if m['type'] == 'READY' and not arm_sent:
                            enabled = True
                            # Publish fresh enabled metadata before asking ARM.
                            state_pub.publish(MotorState(motor_id=2, master_id=18, mode=1, direction=1.,
                                simulated=False, software_offset=0., pmax=12.5, vmax=50., tmax=10.,
                                ready=True, feedback_fresh=True, absolute_position_valid=True,
                                feedback_receive_time=last_rx, phase=2, status=1, output_inhibited=True))
                        if m['type'] == 'ENABLED_READY' and not arm_sent:
                            process.stdin.write(b'ARM\n'); process.stdin.flush(); arm_sent = True
                        if m['type'] == 'CONTROL_READY' and not go_sent:
                            process.stdin.write(b'GO\n'); process.stdin.flush(); go_sent = True
                        if m['type'] == 'START':
                            started = m['started']
                        if m['type'] == 'DONE':
                            done = m
                    if done is not None and process.poll() is not None:
                        break
                    if process.poll() is not None and not done:
                        break
                if process.poll() is None:
                    process.stdin.write(b'ABORT\n'); process.stdin.flush()
                    process.wait(timeout=3)
                if not done:
                    raise AssertionError((case, 'No DONE', messages, (out/'stderr.log').read_text()))
                summary = json.loads((out / 'summary.json').read_text())
                assert started is not None, (case, summary)
                assert summary['success'] == (injected is None), (case, summary)
                if injected:
                    expected = {'stale': 'stale_feedback', 'epoch': 'bus_identity_changed',
                                'foreign': 'foreign_source', 'tail_gap': 'loop_gap', 'absolute_invalid': 'feedback_absolute_invalid'}[injected]
                    assert expected in summary['reason'], (case, summary)
                lines = [json.loads(x) for x in (out / 'commands.jsonl').read_text().splitlines()]
                commands = [x for x in lines if x.get('message_type') == 'MotorSetpoint']
                planned = [x for x in commands if x['phase'] == 'plan']
                assert planned
                for x in planned:
                    base = rows[bisect.bisect_right(times, x['sample_elapsed']) - 1]
                    for field in ('position', 'velocity', 'kp', 'kd'):
                        assert x[field] == float(base[field]), (case, field, x)
                    assert abs(x['candidate_code']) <= 6
                    assert x['applied_code'] == (x['candidate_code'] if mode == 'apply' else 0)
                    assert x['torque'] == float(base['torque']) + (20/4095)*x['applied_code']
                    assert abs(x['advanced_phase_position'] - (x['raw_phase_position'] - .29*.0023)) < 1e-12
                    assert 0 <= x['source_age'] <= .010
                    assert x['feedback_rx'] <= x['feedback_callback'] <= x['step_time'] <= x['monotonic_before']
                assert any(x['candidate_code'] for x in planned)
                assert any(x.get('event') == 'feedback_callback' and x['accepted'] for x in lines)
                neutral = [x for x in lines if x.get('message_type') == 'MotorRequest']
                assert len(neutral) == 1 and neutral[0]['operation'] == MotorRequest.NEUTRAL
                assert all(x[1].operation != MotorRequest.DISABLE for x in mutable['requests'])
                report.append(dict(case=case, mode=mode, injected=injected, success=True,
                    producer_reason=summary['reason'], targets=len(commands), plan_targets=len(planned),
                    feedback_callbacks=summary['feedback_callbacks'], max_gap=summary['max_gap']))
                (out / 'protocol-messages.json').write_text(json.dumps(messages, indent=2))
                print(json.dumps(report[-1]), flush=True)
        (args.output / 'RESULTS.json').write_text(json.dumps(dict(domain=215,
            hardware_used=False, cases=report), indent=2) + '\n')
    finally:
        for s in subscriptions:
            node.destroy_subscription(s)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
