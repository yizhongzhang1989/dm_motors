"""Exercise the isolated producer with four fake readers, never on domain0.

No motor driver, transport, ENABLE, DISABLE, register access, or CAN bus is used.
The test measures DDS publication/delivery only, not physical zero timing.
"""
import argparse
import bisect
import csv
import signal
import json
import os
from pathlib import Path
import subprocess
import time

from large_release_measure import ref

CASES = ('fixed_end', 'external_release', 'partial', 'eof', 'three_readers', 'abort', 'signal')


def observer(role):
    assert 219 <= int(os.environ['ROS_DOMAIN_ID']) <= 225
    assert os.environ['ROS_LOCALHOST_ONLY'] == '1'
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from dm_motor_interfaces.msg import MotorRequest, MotorSetpoint
    rclpy.init()
    node = Node('unloaded_private_' + role, enable_rosout=False, start_parameter_services=False)
    targets, controls, bad = [], [], []

    def target(message):
        if message.client_id != 'identify_unloaded_private':
            bad.append('foreign target')
        targets.append((message.sequence, time.monotonic(), [getattr(message.target, k) for k in ('position','velocity','kp','kd','torque')], message.request_id, message.header.stamp.sec, message.header.stamp.nanosec))

    def control(message):
        if message.client_id != 'identify_unloaded_private' or message.kind != MotorRequest.OPERATION or message.operation != MotorRequest.NEUTRAL:
            bad.append('unexpected control')
        controls.append((message.request_id, time.monotonic()))

    qos = QoSProfile(depth=4096, reliability=ReliabilityPolicy.RELIABLE)
    subscriptions = [node.create_subscription(MotorSetpoint, '/motor_3/target', target, qos),
                     node.create_subscription(MotorRequest, '/motor_3/control', control, qos)]
    os.set_blocking(0, False)
    print(json.dumps(dict(type='READY', role=role)), flush=True)
    started = time.monotonic()
    try:
        while time.monotonic() - started < 38:
            rclpy.spin_once(node, timeout_sec=.001)
            try:
                if os.read(0, 64):
                    break
            except BlockingIOError:
                pass
        print(json.dumps(dict(type='OBSERVED', targets=targets, controls=controls, bad=bad)), flush=True)
    finally:
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


class Child:
    def __init__(self, command, output, name):
        self.log = (output / (name + '.stderr')).open('x')
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=self.log, bufsize=0)
        os.set_blocking(self.process.stdout.fileno(), False)
        self.buffer = b''
        self.rows = []

    def drain(self):
        try:
            while True:
                chunk = os.read(self.process.stdout.fileno(), 65536)
                if not chunk:
                    break
                self.buffer += chunk
        except BlockingIOError:
            pass
        while b'\n' in self.buffer:
            line, self.buffer = self.buffer.split(b'\n', 1)
            self.rows.append(dict(received=time.monotonic(), value=json.loads(line)))

    def send(self, data):
        self.process.stdin.write(data.encode())

    def close(self):
        deadline = time.monotonic() + 3
        while self.process.poll() is None and time.monotonic() < deadline:
            self.drain()
            time.sleep(.001)
        if self.process.poll() is None:
            self.process.kill()
        code = self.process.wait(timeout=2)
        self.drain()
        self.process.stdin.close()
        self.process.stdout.close()
        self.log.close()
        return code


def coordinate(args):
    os.environ['ROS_DOMAIN_ID'] = str(219 + CASES.index(args.case))
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    assert ref(args.binary)['sha256'] == args.binary_sha
    args.output.mkdir()
    readers, producer, error, records = {}, None, None, {}
    trigger = None
    source = Path(__file__).resolve()
    try:
        roles = ('driver', 'parent', 'monitor') if args.case == 'three_readers' else ('driver', 'parent', 'monitor', 'recorder')
        for role in roles:
            readers[role] = Child(['/usr/bin/python3', '-B', str(source), '--observer', role], args.output, role)

        def pump():
            for child in readers.values():
                child.drain()
            if producer:
                producer.drain()

        def wait(predicate, deadline):
            while not predicate():
                assert time.monotonic() < deadline, 'Private fixture deadline'
                pump()
                time.sleep(.0002)
            pump()

        wait(lambda: all(r.rows for r in readers.values()), time.monotonic() + 5)
        command = [str(args.binary), '--plan', str(args.plan), '--client', 'identify_unloaded_private',
                   '--commands', str(args.output / 'commands.jsonl'), '--summary', str(args.output / 'summary.json'),
                   '--ready-timeout', '2', '--required-target-readers', '4']
        producer = Child(command, args.output, 'producer')

        def milestone(kind):
            return next((r['value'] for r in producer.rows if r['value']['type'] == kind), None)

        if args.case != 'three_readers':
            wait(lambda: milestone('READY') is not None, time.monotonic() + 4)
            for command, reply in (('PROBE', 'PROBED'), ('CHECK', 'CHECKED'), ('ARM', 'ARMED'), ('GO', 'START')):
                producer.send(command + '\n')
                wait(lambda: milestone(reply) is not None, time.monotonic() + 2)
            start = milestone('START')['started']
            if args.case in ('external_release', 'partial', 'abort', 'signal'):
                due = start + (25.95 if args.case == 'partial' else .020)
                wait(lambda: time.monotonic() >= due, due + 1)
                if args.case == 'signal':
                    producer.process.send_signal(signal.SIGTERM)
                else:
                    producer.send(dict(external_release='RELEASE 126\n', partial='AB', abort='ABORT\n')[args.case])
            elif args.case == 'eof':
                producer.process.stdin.close()
        wait(lambda: producer.process.poll() is not None, time.monotonic() + 29)
    except BaseException as exc:
        error = repr(exc)
    finally:
        if producer:
            if producer.process.poll() is None:
                try:
                    producer.send('ABORT\n')
                except Exception:
                    pass
            records['producer'] = dict(returncode=producer.close(), rows=producer.rows)
        # Drain reliable delivery before asking each fake reader to finish.
        until = time.monotonic() + .05
        while time.monotonic() < until:
            for reader in readers.values():
                reader.drain()
            time.sleep(.001)
        for reader in readers.values():
            try:
                reader.send('STOP\n')
            except Exception:
                pass
        for role, reader in readers.items():
            records[role] = dict(returncode=reader.close(), rows=reader.rows)
    result = dict(case=args.case, error=error, records=records, domain=int(os.environ['ROS_DOMAIN_ID']),
                  script=ref(source), binary=ref(args.binary), plan=ref(args.plan), hardware_admission=False,
                  scope='Four private fake readers; DDS source withdrawal only, no CAN/native torque/physical timing proof.')
    try:
        assert error is None, error
        summary = json.loads((args.output / 'summary.json').read_text())
        commands = [json.loads(line) for line in (args.output / 'commands.jsonl').open()]
        neutral = [row for row in commands if row['phase'] == 'neutral']
        assert len(neutral) == 1 and commands[-1] == neutral[0]
        assert summary['axes']['3']['neutral_dds_acked'] and summary['release_protocol'] == 'unloaded_fixed26_v1'
        expected_reason = dict(fixed_end='fixed_plan_end', external_release='invalid_command',
                               partial='partial_command_at_endpoint', abort='stdin_abort', signal='signal_15',
                               eof='stdin_eof', three_readers='discovery_timeout')[args.case]
        assert summary['reason'] == expected_reason, summary
        assert summary['success'] == (args.case == 'fixed_end')
        assert records['producer']['returncode'] == (0 if args.case == 'fixed_end' else 1)
        plan = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(args.plan.open())]
        knots = [row['time'] for row in plan]
        assert len(plan) == 13001 and knots[-1] == 26 and all(row['axis'] == 3 for row in plan)
        targets = [row for row in commands if row['phase'] != 'neutral']
        for row in targets:
            index = bisect.bisect_right(knots, row['sample_elapsed']) - 1
            assert 0 <= index < 13000
            assert all(row[k] == plan[index][k] for k in ('position','velocity','kp','kd','torque'))
            assert row['request_id'] == row['sequence'] and row['valid_for'] == .05
            assert row['source'] == 'identify_unloaded_private' and not row['hold_until_lease_expiry']
            if row['phase'] == 'plan':
                assert 0 <= row['sample_elapsed'] <= row['monotonic_before'] - summary['started'] < 26
        # Publication follows the absolute2ms clock; missed slots are not replayed.
        # Audit every actual sample, not a fictional requirement for13000 deliveries.
        if args.case == 'fixed_end':
            plan_rows = [row for row in targets if row['phase'] == 'plan']
            gaps = [plan_rows[0]['monotonic_before'] - summary['started'],
                    summary['started'] + 26 - plan_rows[-1]['monotonic_before']]
            gaps += [b['monotonic_before'] - a['monotonic_before'] for a,b in zip(plan_rows,plan_rows[1:])]
            assert max(gaps) <= .020
            assert len(plan_rows) >= .95 * 13000
            assert summary['release_trigger'] == summary['started'] + 26
            result['plan_publications'] = len(plan_rows)
            result['plan_max_gap_ms'] = max(gaps)*1000
        for role in readers:
            observed = [r['value'] for r in records[role]['rows'] if r['value']['type'] == 'OBSERVED']
            assert len(observed) == 1 and not observed[0]['bad'] and records[role]['returncode'] == 0
            assert len(observed[0]['controls']) == 1
            sequences = [row[0] for row in observed[0]['targets']]
            assert sequences == list(range(1, len(sequences) + 1))
            assert len(sequences) == summary['axes']['3']['last_sequence']
            assert len(observed[0]['targets']) == len(targets)
            for delivery, sent in zip(observed[0]['targets'], targets):
                assert delivery[2] == [sent[k] for k in ('position','velocity','kp','kd','torque')]
                assert delivery[3:] == [sent['request_id'], sent['stamp_sec'], sent['stamp_nanosec']]
        if args.case == 'fixed_end':
            delay = neutral[0]['monotonic_before'] - summary['release_trigger']
            assert 0 <= delay <= .004
            result['trigger_to_neutral_publish_ms'] = delay * 1000
        result.update(passed=True, summary=ref(args.output / 'summary.json'), commands=ref(args.output / 'commands.jsonl'))
    except BaseException as exc:
        result.update(passed=False, audit_error=repr(exc))
    with (args.output / 'RESULT.json').open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    print(args.case, result['passed'], result.get('audit_error', ''), flush=True)
    assert result['passed']


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--observer')
    parser.add_argument('--case', choices=CASES)
    parser.add_argument('--binary', type=Path)
    parser.add_argument('--binary-sha')
    parser.add_argument('--plan', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    observer(args.observer) if args.observer else coordinate(args)
