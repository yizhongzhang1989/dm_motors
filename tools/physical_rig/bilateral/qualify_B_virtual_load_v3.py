"""Finite virtual B target/transport workload; never admits a physical backend."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from named_B_lifecycle_v2 import configure, thread_states as threads, validate_environment, validate_loaded_gap


def ref(path):
    return dict(path=str(path), sha256=hashlib.sha256(Path(path).read_bytes()).hexdigest())


def put(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, indent=2, allow_nan=False); stream.write('\n')


def run(configuration, output):
    import yaml
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from dm_motor_interfaces.msg import MotorState, MotorRequest, MotorReply, MotorSetpoint, MotorTarget
    from can_bus.msg import Frame, Status
    from std_msgs.msg import UInt64MultiArray
    assert os.environ.get('ROS_DOMAIN_ID') == '209' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    assert not os.environ.get('LD_PRELOAD')
    c = json.loads(configuration.read_text())
    assert c['virtual_only'] and c['namespace'].startswith('/session2002/')
    assert c['bus'] == c['namespace'] + '/can/main' and c['mode'] in ('ordinary', 'rt')
    output.mkdir(exist_ok=False)
    os.sched_setaffinity(0, {c['fixture_cpu']})
    for job in c['jobs']:
        assert ref(job['binary']['path']) == job['binary']
        assert ref(job['parameters']['path']) == job['parameters']
        pars = yaml.safe_load(Path(job['parameters']['path']).read_text())['/**']['ros__parameters']
        if job['role'] == 'broker':
            assert pars['backend'] == 'virtual' and pars['port'] == ''
        else:
            assert pars['can_bus_namespace'] == c['bus']
        if job['role'] == 'B':
            assert pars['require_virtual_bus'] is True and pars['motor_id'] == 2
        assert ref(job['environment']['path']) == job['environment']
        env = json.loads(Path(job['environment']['path']).read_text())
        assert env.get('ROS_DOMAIN_ID') == '209' and env.get('ROS_LOCALHOST_ONLY') == '1'
        if job['role'] == 'B':
            validate_environment(job['binary'], env, private=True)
        else:
            assert not any(env.get(k) for k in ('LD_PRELOAD','DM_GAP_RANGE_SCOPE','RMW_FASTRTPS_PUBLICATION_MODE'))
        assert job['command'][0] == job['binary']['path']
        assert any(v.startswith('__ns:=' + c['namespace']) for v in job['command'])
    rclpy.init()
    node = Node('load_coordinator', namespace=c['namespace'], enable_rosout=False)
    reliable = QoSProfile(depth=8192, reliability=ReliabilityPolicy.RELIABLE)
    best = QoSProfile(depth=8192, reliability=ReliabilityPolicy.BEST_EFFORT)
    state, bus, replies, wire, states, targets = [None], [None], [], [], [], []
    children, logs, events = {}, [], []
    failure = None; trace = None; load = None; schedule = None; seq = 0; request_id = 100000
    prefix = c['namespace'] + '/motor_2/'

    def got_state(msg):
        state[0] = msg
        states.append(dict(at=time.monotonic(), phase=msg.phase, status=msg.status,
            ready=msg.ready, simulated=msg.simulated, feedback_receive_time=msg.feedback_receive_time,
            feedback_age=msg.feedback_age, feedback_count=msg.feedback_count,
            period_ms=msg.period_ms, max_period_ms=msg.max_period_ms,
            control_cycle_count=msg.control_cycle_count, deadline_misses=msg.deadline_misses,
            accepted=msg.accepted_target_sequence, applied=msg.applied_target_sequence,
            active_source=msg.active_source, target_active=msg.target_active,
            host_fault=msg.host_fault, device_fault=msg.device_fault, error=msg.error))

    def got_wire(kind, msg):
        wire.append(dict(kind=kind, at=time.monotonic(), received_steady=msg.received_steady,
            can_id=msg.can_id, data=bytes(msg.data).hex(), length=msg.length))

    subscriptions = [node.create_subscription(MotorState, prefix+'state', got_state, best),
        node.create_subscription(MotorReply, prefix+'control_result', lambda m: replies.append(m), reliable),
        node.create_subscription(Frame, c['bus']+'/rx', lambda m: got_wire('RX', m), reliable),
        node.create_subscription(Frame, c['bus']+'/tx_observed', lambda m: got_wire('TX', m), reliable),
        node.create_subscription(Status, c['bus']+'/status', lambda m: bus.__setitem__(0, m),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))]
    control = node.create_publisher(MotorRequest, prefix+'control', reliable)
    target = node.create_publisher(MotorSetpoint, prefix+'target', QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))

    heartbeat = [node.create_publisher(UInt64MultiArray, c['bus']+'/'+name, 1)
                 for name in ('supervision_owner', 'supervision_monitor')]
    heartbeat_sequence = 0; heartbeat_due = 0.

    def spin():
        nonlocal heartbeat_sequence, heartbeat_due
        now = time.monotonic()
        if bus[0] is not None and bus[0].ready and now >= heartbeat_due:
            heartbeat_sequence += 1; heartbeat_due = now + .004
            for pub in heartbeat:
                pub.publish(UInt64MultiArray(data=[bus[0].epoch, heartbeat_sequence, time.monotonic_ns()]))
        rclpy.spin_once(node, timeout_sec=.0002)

    def until(predicate, duration):
        end = time.monotonic() + duration
        while not predicate():
            assert time.monotonic() < end, 'Private condition timeout'
            assert all(p.poll() is None for p in children.values()), 'Private core exited'
            spin()

    def request(operation):
        nonlocal request_id
        assert state[0] is not None and state[0].simulated
        assert bus[0] is not None and bus[0].backend == 'virtual' and not bus[0].port
        request_id += 1
        msg = MotorRequest(client_id=c['source'], request_id=request_id, valid_for=.05, kind=2, operation=operation)
        msg.header.stamp = node.get_clock().now().to_msg()
        at = time.monotonic(); control.publish(msg)
        events.append(dict(kind='request', operation=operation, at=at, request_id=request_id))
        until(lambda: any(m.client_id == c['source'] and m.request_id == request_id for m in replies), 1.)
        reply = next(m for m in replies if m.client_id == c['source'] and m.request_id == request_id)
        assert reply.success, reply.message
        return at

    try:
        for job in c['jobs']:
            log = (output/(job['role']+'.log')).open('x'); logs.append(log)
            p = subprocess.Popen(job['command'], env=json.loads(Path(job['environment']['path']).read_text()), stdout=log, stderr=log, start_new_session=True)
            children[job['role']] = p
            ticks = Path('/proc', str(p.pid), 'stat').read_text().rsplit(') ', 1)[1].split()[19]
            put(output/(job['role']+'-SPAWN.json'), dict(pid=p.pid, start_ticks=ticks,
                command=job['command'], binary=job['binary'], environment=job['environment'], domain=209))
        until(lambda: state[0] is not None and state[0].ready and state[0].simulated
            and state[0].phase == state[0].status == 0 and state[0].feedback_fresh
            and bus[0] is not None and bus[0].backend == 'virtual' and not bus[0].port
            and bus[0].ready and bus[0].endpoint_ready, 15.)
        until(lambda: control.get_subscription_count() == 1 and target.get_subscription_count() == 1, 3.)
        # Compare the same CPU placement in both modes. Only B policy differs.
        for role, process in children.items():
            cpu = c['driver_cpu'] if role == 'B' else 10 if role == 'broker' else 11
            for tid in threads(process.pid):
                os.sched_setaffinity(tid, {cpu})
        bjob = next(j for j in c['jobs'] if j['role'] == 'B')
        maps = Path('/proc', str(children['B'].pid), 'maps').read_text()
        validate_loaded_gap(bjob['binary'], maps)
        (output/'B-maps.txt').write_text(maps)
        if c['mode'] == 'rt':
            job = next(j for j in c['jobs'] if j['role'] == 'B')
            schedule = configure(children['B'], job['binary'], c['launcher'], Path(job['parameters']['path']).parent, pump=spin, private=True)
            put(output/'SCHEDULING.json', schedule)
        else:
            put(output/'SCHEDULING.json', dict(passed=True, mode='ordinary', threads=threads(children['B'].pid)))
        b = next(j for j in c['jobs'] if j['role'] == 'B')
        ticks = Path('/proc', str(children['B'].pid), 'stat').read_text().rsplit(') ', 1)[1].split()[19]
        observer = Path(__file__).with_name('capture_driver_threads.py')
        log = (output/'threads.log').open('x'); logs.append(log)
        command = ['/usr/bin/taskset', '-c', str(c['observer_cpu']), '/usr/bin/python3', '-B', str(observer),
            '--pid', str(children['B'].pid), '--start-ticks', ticks,
            '--binary', b['binary']['path'], '--binary-sha256', b['binary']['sha256'],
            '--duration', '6', '--output', str(output/'THREADS.json')]
        trace = subprocess.Popen(command, stdout=log, stderr=log)
        # Both virtual peer messages are supplied by this fixture, not independent
        # safety owners. The physical independence claim is deliberately absent.
        until(lambda: all(pub.get_subscription_count() == 1 for pub in heartbeat), 2.)
        ready_until = time.monotonic() + .05
        while time.monotonic() < ready_until: spin()
        request(1)
        until(lambda: state[0].phase == 2 and state[0].status == 1, 2.)
        origin = state[0].native_position
        started = time.monotonic(); events.append(dict(kind='active_start', at=started))
        duration = c['normal_duration_s'] + c['competition_duration_s']; due = started
        while time.monotonic() < started + duration:
            now = time.monotonic()
            if load is None and now >= started + c['normal_duration_s']:
                load = subprocess.Popen(['/usr/bin/python3', '-B', '-c',
                    'import os,time;os.sched_setaffinity(0,{14});end=time.monotonic()+3\nwhile time.monotonic()<end:pass'],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                events.append(dict(kind='competition_start', at=now, pid=load.pid))
            if now >= due:
                seq += 1
                message = MotorSetpoint(client_id=c['source'], request_id=seq, sequence=seq, valid_for=.05,
                    target=MotorTarget(mode=1, position=origin+.003*math.sin(2*math.pi*(now-started)), kp=20., kd=1.))
                message.header.stamp = node.get_clock().now().to_msg()
                target.publish(message); targets.append(dict(sequence=seq, at=now))
                due = started + (math.floor((time.monotonic()-started)*500)+1)/500
            spin()
            assert all(p.poll() is None for p in children.values())
            assert state[0].simulated and not state[0].host_fault and not state[0].device_fault, state[0].error
        events.append(dict(kind='active_end', at=time.monotonic()))
        assert state[0].active_source == c['source'] and state[0].target_active and state[0].applied_target_sequence > 0
        request(10)  # Original source withdrawal before ordinary disable.
        stop_at = request(2)
        until(lambda: state[0].phase == state[0].status == 0 and not state[0].target_active
            and not state[0].active_source, 2.)
        off_at = time.monotonic(); events.append(dict(kind='off_confirmed', at=off_at, stop_at=stop_at))
        while time.monotonic() < off_at + c['off_tail_s']:
            spin(); assert state[0].simulated and state[0].phase == state[0].status == 0 and not state[0].target_active
        events.append(dict(kind='off_tail_end', at=time.monotonic()))
        if load.poll() is None:
            load.terminate()
        load.wait(timeout=2.)
        until(lambda: trace.poll() is not None, 4.)
        trace.wait()
        assert trace.returncode == 0, 'Named-thread observer failed'
    except BaseException as error:
        import traceback
        failure = traceback.format_exc()
    finally:
        cleanup = []
        for name, process in [('load', load), ('trace', trace), *reversed(list(children.items()))]:
            if process is None:
                continue
            forced = False
            if process.poll() is None:
                process.send_signal(signal.SIGINT if name in children else signal.SIGTERM)
                end = time.monotonic() + 3.
                while process.poll() is None and time.monotonic() < end:
                    spin()
                if process.poll() is None:
                    process.kill(); process.wait(timeout=2.); forced = True
                else: process.wait()
            cleanup.append(dict(role=name, pid=process.pid, returncode=process.returncode, forced=forced, reaped=True))
        for log in logs: log.close()
        node.destroy_node(); rclpy.shutdown()
        for name, rows in [('wire', wire), ('states', states), ('targets', targets)]:
            with (output/(name+'.jsonl')).open('x') as stream:
                for row in rows: stream.write(json.dumps(row, separators=(',', ':'))+'\n')
        result = dict(completed=failure is None, failure=failure, configuration=ref(configuration),
            source=ref(Path(__file__)), scheduling_component=ref(Path(__file__).with_name('named_B_lifecycle_v2.py')),
            events=events, targets=len(targets), children=cleanup, physical_calls=0,
            virtual_coordinator_supplies_both_supervision_peers=True, independent_fault_owners_qualified=False,
            hardware_admission=False, scope='Virtual B driver protocol and timing comparison; independent raw audit required.')
        put(output/'RESULT.json', result)
    print(json.dumps(dict(completed=result['completed'], failure=failure, targets=len(targets),
                         children=cleanup)), flush=True)
    return 0 if result['completed'] else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    raise SystemExit(run(args.config.resolve(), args.output.resolve()))
