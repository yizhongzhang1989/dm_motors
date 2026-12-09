"""Private DDS tests of A's finite producer; no driver, CAN or motor operations.

A_OFF timestamps here are deliberately synthetic: this tests publication and
termination only. Hardware off evidence remains the supervisors' obligation.
"""
import argparse
import csv
import json
import os
from pathlib import Path
import signal
import time

from large_release_measure import ref
from unloaded_stream_private import Child as BaseChild

CASES = ('normal_off', 'missing_off', 'partial_off', 'early_off', 'abort', 'eof', 'signal', 'three_readers')
SOURCE = 'identify_A_damping_private'
DOMAINS = (226, 227, 228, 229, 230, 231, 232, 218)


class Child(BaseChild):
    # Middleware startup errors may be printed to stdout. Preserve them without
    # letting JSON parsing prevent cleanup of this fixture's fake readers.
    def __init__(self, command, output, name):
        super().__init__(command, output, name)
        self.raw = (output / (name + '.stdout.raw')).open('xb')

    def drain(self):
        try:
            while True:
                chunk = os.read(self.process.stdout.fileno(), 65536)
                if not chunk:
                    break
                self.raw.write(chunk)
                self.raw.flush()
                self.buffer += chunk
        except BlockingIOError:
            pass
        while b'\n' in self.buffer:
            line, self.buffer = self.buffer.split(b'\n', 1)
            try:
                value = json.loads(line)
            except (ValueError, UnicodeDecodeError):
                value = dict(type='NON_JSON', text=line.decode(errors='replace'))
            self.rows.append(dict(received=time.monotonic(), value=value))

    def close(self):
        try:
            return super().close()
        finally:
            self.raw.close()



def observer(role):
    assert int(os.environ['ROS_DOMAIN_ID']) in DOMAINS
    assert os.environ['ROS_LOCALHOST_ONLY'] == '1'
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from dm_motor_interfaces.msg import MotorRequest, MotorSetpoint
    rclpy.init()
    node = Node('a_damping_private_' + role, enable_rosout=False, start_parameter_services=False)
    targets, controls, bad = [], [], []

    def target(message):
        if message.client_id != SOURCE:
            bad.append('foreign target')
        targets.append((message.sequence, time.monotonic(), [getattr(message.target, k)
            for k in ('position', 'velocity', 'kp', 'kd', 'torque')], message.request_id,
            message.header.stamp.sec, message.header.stamp.nanosec))

    def control(message):
        if message.client_id != SOURCE or message.kind != MotorRequest.OPERATION or message.operation != MotorRequest.NEUTRAL:
            bad.append('unexpected control')
        controls.append((message.request_id, time.monotonic()))

    qos = QoSProfile(depth=4096, reliability=ReliabilityPolicy.RELIABLE)
    subscriptions = [node.create_subscription(MotorSetpoint, '/motor_1/target', target, qos),
                     node.create_subscription(MotorRequest, '/motor_1/control', control, qos)]
    os.set_blocking(0, False)
    print(json.dumps(dict(type='READY', role=role)), flush=True)
    start = time.monotonic()
    try:
        while time.monotonic() - start < 42:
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


def coordinate(args):
    os.environ['ROS_DOMAIN_ID'] = str(DOMAINS[CASES.index(args.case)])
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    assert 'LD_PRELOAD' not in os.environ
    assert ref(args.binary)['sha256'] == args.binary_sha
    args.output.mkdir()
    readers, producer, error, records = {}, None, None, {}
    source = Path(__file__).resolve()
    synthetic_off = None
    try:
        roles = ('driver', 'parent', 'monitor') if args.case == 'three_readers' else ('driver', 'parent', 'monitor', 'recorder')
        for role in roles:
            readers[role] = Child(['/usr/bin/python3', '-B', str(source), '--observer', role], args.output, role)

        def pump():
            for reader in readers.values():
                reader.drain()
            if producer:
                producer.drain()

        def wait(predicate, deadline):
            while not predicate():
                assert time.monotonic() < deadline, 'Private fixture deadline'
                pump()
                time.sleep(.0002)
            pump()

        wait(lambda: all(any(v['value']['type'] == 'READY' for v in r.rows) for r in readers.values()), time.monotonic() + 5)
        producer = Child([str(args.binary), '--plan', str(args.plan), '--client', SOURCE,
            '--commands', str(args.output/'commands.jsonl'), '--summary', str(args.output/'summary.json'),
            '--ready-timeout', '2', '--required-target-readers', '4'], args.output, 'producer')

        def milestone(kind):
            return next((r['value'] for r in producer.rows if r['value']['type'] == kind), None)

        if args.case != 'three_readers':
            wait(lambda: milestone('READY') is not None, time.monotonic() + 4)
            for command, reply in (('PROBE', 'PROBED'), ('CHECK', 'CHECKED'), ('ARM', 'ARMED'), ('GO', 'START')):
                producer.send(command + '\n')
                wait(lambda: milestone(reply) is not None, time.monotonic() + 2)
            start = milestone('START')['started']
            delay = 31.2 if args.case == 'normal_off' else 31.45 if args.case == 'partial_off' else .020
            if args.case not in ('missing_off', 'eof'):
                wait(lambda: time.monotonic() >= start + delay, start + delay + 1)
                if args.case == 'normal_off':
                    synthetic_off = time.monotonic()
                    producer.send(f'A_OFF {synthetic_off:.17g}\n')
                elif args.case == 'partial_off':
                    producer.send('A_OFF ')
                elif args.case == 'early_off':
                    producer.send(f'A_OFF {time.monotonic():.17g}\n')
                elif args.case == 'signal':
                    producer.process.send_signal(signal.SIGTERM)
                else:
                    producer.send('ABORT\n')
            elif args.case == 'eof':
                producer.process.stdin.close()
        wait(lambda: producer.process.poll() is not None, time.monotonic() + 34)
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
        script=ref(source), child_helper=ref(Path(__file__).with_name('unloaded_stream_private.py')),
        binary=ref(args.binary), plan=ref(args.plan), hardware_admission=False,
        synthetic_off=synthetic_off, scope='Private fake readers only. A_OFF is synthetic, not hardware DISABLE proof. No driver, CAN, ENABLE/DISABLE or B/C publisher.')
    try:
        assert error is None, error
        assert all(v['value']['type'] != 'NON_JSON' for r in records.values() for v in r['rows'])
        normal = args.case == 'normal_off'
        summary = json.loads((args.output/'summary.json').read_text())
        commands = [json.loads(line) for line in (args.output/'commands.jsonl').open()]
        neutral = [row for row in commands if row['phase'] == 'neutral']
        assert len(neutral) == (0 if normal else 1)
        if not normal:
            assert commands[-1] == neutral[0] and summary['axes']['1']['neutral_dds_acked']
        else:
            assert summary['final_targets_dds_acked'] and summary['release_trigger'] == synthetic_off
            assert synthetic_off <= summary['release_received'] <= summary['ended'] <= synthetic_off + .020
        assert summary['success'] == normal and summary['off_notice_received'] == normal
        assert summary['release_protocol'] == 'A_constantD1_until_disabled_v1'
        assert records['producer']['returncode'] == (0 if normal else 1)
        expected = dict(normal_off={'A_disabled_feedback_notice'},
            missing_off={'A_off_notice_timeout','A_off_notice_missing','target_publish_crossed_A_deadline'},
            partial_off={'A_off_notice_timeout','A_off_notice_missing','target_publish_crossed_A_deadline'},
            early_off={'invalid_off_clock'}, abort={'stdin_abort'}, eof={'stdin_eof'},
            signal={'signal_15'}, three_readers={'discovery_timeout'})[args.case]
        assert summary['reason'] in expected, summary['reason']
        plan = list(csv.DictReader(args.plan.open()))
        assert len(plan) == 2 and float(plan[1]['time']) == 31.5
        targets = [row for row in commands if row['phase'] != 'neutral']
        for row in targets:
            assert row['axis'] == 1 and all(row[k] == float(plan[0][k]) for k in ('position','velocity','kp','kd','torque'))
            assert row['request_id'] == row['sequence'] and row['valid_for'] == .05
            assert row['source'] == SOURCE and not row['hold_until_lease_expiry']
            if row['phase'] == 'plan':
                assert 0 <= row['sample_elapsed'] <= row['monotonic_before'] - summary['started'] < 31.5
        if args.case in ('normal_off', 'missing_off', 'partial_off'):
            rows = [r for r in targets if r['phase'] == 'plan']
            end = synthetic_off if normal else summary['started'] + 31.5
            gaps = [rows[0]['monotonic_before'] - summary['started'], max(0,end-rows[-1]['monotonic_before'])]
            gaps += [b['monotonic_before']-a['monotonic_before'] for a,b in zip(rows,rows[1:])]
            assert max(gaps) <= .020 and len(rows) >= .95*(end-summary['started'])*500
            result.update(plan_publications=len(rows), plan_max_gap_ms=max(gaps)*1000)
        for role in readers:
            observed = [r['value'] for r in records[role]['rows'] if r['value']['type'] == 'OBSERVED']
            assert len(observed) == 1 and not observed[0]['bad'] and records[role]['returncode'] == 0
            assert len(observed[0]['controls']) == len(neutral)
            assert [r[0] for r in observed[0]['targets']] == list(range(1,summary['axes']['1']['last_sequence']+1))
            assert len(observed[0]['targets']) == len(targets)
            for delivery,sent in zip(observed[0]['targets'],targets):
                assert delivery[2] == [sent[k] for k in ('position','velocity','kp','kd','torque')]
                assert delivery[3:] == [sent['request_id'],sent['stamp_sec'],sent['stamp_nanosec']]
        result.update(passed=True, summary=ref(args.output/'summary.json'), commands=ref(args.output/'commands.jsonl'))
    except BaseException as exc:
        result.update(passed=False, audit_error=repr(exc))
    with (args.output/'RESULT.json').open('x') as out:
        json.dump(result,out,indent=2,allow_nan=False)
    print(args.case,result['passed'],result.get('audit_error',''),flush=True)
    assert result['passed']


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--observer')
    parser.add_argument('--case',choices=CASES)
    parser.add_argument('--binary',type=Path)
    parser.add_argument('--binary-sha')
    parser.add_argument('--plan',type=Path)
    parser.add_argument('--output',type=Path)
    args = parser.parse_args()
    observer(args.observer) if args.observer else coordinate(args)
