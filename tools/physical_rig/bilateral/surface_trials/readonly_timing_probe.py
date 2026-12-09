"""Finite read-only bus/feedback timing measurement, optionally with two observers.

Creates subscriptions only. Observer children remain unarmed and never call
operation(), request_capabilities(), or publish targets. No hardware writes.
"""
import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def ref(path):
    p = Path(path).resolve()
    return dict(path=str(p), sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def write(path, value):
    with Path(path).open('x') as out:
        json.dump(value, out, indent=2, allow_nan=False)
        out.write('\n')


def observer(args):
    sys.path.insert(0, args.observer_source)
    from ac_independent_io import Observer
    c = json.loads(Path(args.config).read_text())
    o = Observer(c, args.role)
    start, cpu = time.monotonic(), time.process_time()
    pumps = idle_waits = 0
    error = None
    try:
        while time.monotonic() - start < args.seconds:
            previous = sum(o.counts.values()) + sum(r.sequence for r in o.raw.values())
            o.pump(False)
            pumps += 1
            current = sum(o.counts.values()) + sum(r.sequence for r in o.raw.values())
            if args.idle_wait and current == previous:
                time.sleep(args.idle_wait)
                idle_waits += 1
        assert not o.requests and o.proof.armed is None
    except BaseException as exc:
        error = repr(exc)
    finally:
        elapsed, used = time.monotonic() - start, time.process_time() - cpu
        proof, closure = o.proof.report(), o.close()
        write(args.output, dict(error=error, proof=proof, closure=closure,
              elapsed=elapsed, cpu_seconds=used, pumps=pumps, idle_waits=idle_waits,
              idle_wait_s=args.idle_wait, requests=o.requests, source=ref(__file__)))
    return int(error is not None or bool(closure['errors']))


def probe(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from can_bus.msg import TxFrame, Frame
    from dm_motor_interfaces.msg import MotorFeedback, MotorPositionObservation, MotorRequest, MotorSetpoint
    out = Path(args.output)
    out.mkdir()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('readonly_timing_' + str(os.getpid()), start_parameter_services=False, enable_rosout=False)
    subscriptions, children, streams = [], [], []
    counts, failures = {}, []
    trace = gzip.open(out/'trace.jsonl.gz', 'xt', compresslevel=1)
    started = time.monotonic()
    cursor = 0

    def emit(kind, row):
        counts[kind] = counts.get(kind, 0) + 1
        trace.write(json.dumps(dict(kind=kind, callback=time.monotonic(), **row), separators=(',', ':'))+'\n')

    def wire(msg, kind):
        f = msg.frame if kind == 'submission' else msg
        row = dict(id=f.can_id, data=bytes(f.data).hex(), ns=f.received_steady)
        if kind == 'submission':
            row.update(sent=msg.sent_steady, sequence=msg.sequence, token=msg.token,
                       priority=msg.priority, active=msg.active)
        emit(kind, row)
        if kind == 'TX' and f.can_id in (1, 2, 3):
            failures.append('Unexpected axis command on disabled bus')

    def add(typ, topic, callback, reliable=True):
        q = QoSProfile(depth=4096, reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)
        sub = node.create_subscription(typ, topic, callback, q)
        subscriptions.append((sub, callback))

    add(TxFrame, '/can/main/tx', lambda msg: wire(msg, 'submission'))
    add(Frame, '/can/main/tx_observed', lambda msg: wire(msg, 'TX'))
    add(Frame, '/can/main/rx', lambda msg: wire(msg, 'RX'))
    for axis in (1, 2, 3):
        add(MotorFeedback, f'/motor_{axis}/feedback',
            lambda msg, a=axis: emit('feedback', dict(axis=a, ns=round(msg.receive_time*1e9),
                 count=msg.feedback_count, active=msg.target_active)), False)
        add(MotorPositionObservation, f'/motor_{axis}/position_observation',
            lambda msg, a=axis: emit('native', dict(axis=a, requested=msg.requested_steady,
                 tx=msg.tx_steady, rx=msg.rx_steady, completed=msg.completed_steady, valid=msg.valid)), False)
        add(MotorRequest, f'/motor_{axis}/control',
            lambda msg, a=axis: emit('control', dict(axis=a, operation=msg.operation, request_kind=msg.kind, source=msg.client_id)))
        add(MotorSetpoint, f'/motor_{axis}/target',
            lambda msg, a=axis: emit('target', dict(axis=a, source=msg.client_id, sequence=msg.sequence)))
    error = None
    loaded = None
    pause = None
    try:
        while time.monotonic() - started < args.seconds + 8.:
            if args.observer_source and loaded is None and time.monotonic() - started >= 4.:
                loaded = time.monotonic()
                for role in ('parent', 'monitor'):
                    log = (out/(role+'.log')).open('xb'); streams.append(log)
                    command = [sys.executable, '-B', str(Path(__file__).resolve()), '--child', '--role', role,
                        '--config', args.config, '--observer-source', args.observer_source,
                        '--output', str(out/(role+'.json')), '--seconds', str(args.seconds),
                        '--idle-wait', str(args.idle_wait)]
                    process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log, stderr=log)
                    children.append((role, process))
                emit('LOAD_START', dict(pids=[p.pid for _, p in children]))
            if args.pause_parent and loaded is not None:
                parent = next(p for role, p in children if role=='parent')
                if pause is None and time.monotonic()-loaded>=3.:
                    assert parent.poll() is None
                    parent.send_signal(signal.SIGSTOP)
                    pause=dict(pid=parent.pid,stopped=time.monotonic(),resumed=None)
                    emit('PARENT_PAUSE', dict(pause))
                elif pause is not None and pause['resumed'] is None and time.monotonic()-pause['stopped']>=2.8:
                    parent.send_signal(signal.SIGCONT)
                    pause['resumed']=time.monotonic()
                    emit('PARENT_RESUME', dict(pause))
            idle = 0
            for _ in range(128):
                sub, callback = subscriptions[cursor]
                cursor = (cursor+1) % len(subscriptions)
                with sub.handle:
                    result = sub.handle.take_message(sub.msg_type, sub.raw)
                if result is None:
                    idle += 1
                else:
                    idle = 0
                    callback(result[0])
                if idle == len(subscriptions):
                    time.sleep(.0001)
                    break
            if children and all(p.poll() is not None for _, p in children):
                break
    except BaseException as exc:
        error = repr(exc)
    finally:
        # Child loops are finite and never armed. No signals or hardware commands.
        reaped = []
        if pause is not None and pause['resumed'] is None:
            parent.send_signal(signal.SIGCONT)
            pause['resumed']=time.monotonic()
        for role, p in children:
            reaped.append(dict(role=role, pid=p.pid, returncode=p.wait(timeout=args.seconds+5.)))
        for stream in streams:
            stream.close()
        trace.close()
        node.destroy_node(); rclpy.shutdown()
        write(out/'RESULT.json', dict(error=error, failures=failures, counts=counts,
            started=started, ended=time.monotonic(), load_started=loaded, children=reaped,
            pause=pause,
            idle_wait_s=args.idle_wait, source=ref(__file__), trace=ref(out/'trace.jsonl.gz'),
            scope='Read-only disabled-bus load comparison; no active native80 or motion qualification.'))
    return int(error is not None or bool(failures) or any(r['returncode'] for r in reaped))


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--output', required=True)
    p.add_argument('--seconds', type=float, default=8.)
    p.add_argument('--observer-source')
    p.add_argument('--config')
    p.add_argument('--idle-wait', type=float, default=0.)
    p.add_argument('--child', action='store_true')
    p.add_argument('--pause-parent', action='store_true')
    p.add_argument('--role', choices=('parent', 'monitor'))
    a = p.parse_args()
    if not 1 <= a.seconds <= 15 or not 0 <= a.idle_wait <= .0005:
        p.error('Finite duration and <=500us idle wait required')
    raise SystemExit(observer(a) if a.child else probe(a))
