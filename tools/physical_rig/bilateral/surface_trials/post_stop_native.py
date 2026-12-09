"""Finite read-only observer, armed causally after an observed active-to-FD episode.

This process never sends an enable, target, STOP, or register write. The motor
controller and its independent stop monitor retain ownership of motion safety.
Only a negative, matched ARM reply permits a new request; an unknown outcome
never does. An accepted interval cannot be renewed by this process.
"""
import argparse
import gc
import hashlib
import json
import os
import sys
import time
from collections import deque
from pathlib import Path
from post_stop_events import EventPipe
from post_stop_capture_drain import CaptureDrain

AXES = (1, 3)
TRANSIENT = 'disabled observation requires fresh idle disabled MIT axis'
STATE_FIELDS = ('motor_id', 'phase', 'status', 'target_active', 'task_active',
                'active_source', 'control_owner', 'host_fault', 'device_fault',
                'feedback_fresh', 'absolute_position_valid', 'feedback_age',
                'simulated', 'feedback_receive_time', 'feedback_count', 'ready',
                'position', 'velocity', 'torque')
FRAME_FIELDS = ('can_id', 'channel', 'extended', 'rtr', 'error', 'fd', 'brs',
                'length', 'received_steady')
SUBMISSION_FIELDS = ('token', 'epoch', 'sequence', 'priority', 'active', 'sent_steady')


def project_frame(msg):
    value = {key: getattr(msg, key) for key in FRAME_FIELDS}
    value['data'] = list(msg.data)
    value['header'] = dict(stamp=dict(sec=msg.header.stamp.sec,
                                    nanosec=msg.header.stamp.nanosec),
                           frame_id=msg.header.frame_id)
    return value


def project(kind, msg, source, convert):
    """Keep exact wire/submission content; avoid unused nested 1500Hz state data."""
    if kind == 'state':
        return {key: getattr(msg, key) for key in STATE_FIELDS}
    if kind == 'reply' and msg.client_id != source:
        return None
    if kind in ('wire_rx', 'wire_tx'):
        return project_frame(msg)
    if kind == 'submission':
        value = {key: getattr(msg, key) for key in SUBMISSION_FIELDS}
        value['valid_for'] = dict(sec=msg.valid_for.sec, nanosec=msg.valid_for.nanosec)
        value['frame'] = project_frame(msg.frame)
        return value
    return convert(msg)


def ref(path):
    path = Path(path)
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def write(path, value):
    with Path(path).open('x') as stream:
        json.dump(value, stream, allow_nan=False)
        stream.write('\n')


class Gate:
    """One axis: wire timestamps fence feedback; host time bounds requests."""
    def __init__(self):
        self.fc = self.active = self.fd = self.off_rx = None
        self.pending = self.accepted = None
        self.attempts = []
        self.next_try = 0

    def eligible(self, now, off_state):
        if self.fd is None or self.pending is not None or self.accepted is not None:
            return False
        if now >= self.fd + 40_000_000:
            raise RuntimeError('Post-FD ARM fixed40ms deadline')
        return (self.fc is not None and self.active is not None
                and self.fc <= self.active < self.fd
                and self.off_rx is not None and self.fd < self.off_rx <= now
                and now-self.off_rx < 20_000_000 and off_state
                and now >= self.next_try and len(self.attempts) < 10)

    def sent(self, request_id, now):
        assert self.pending is None and self.accepted is None
        self.pending = dict(request_id=request_id, sent_ns=now)
        self.attempts.append(self.pending)

    def reply(self, request_id, now, success, message):
        if self.pending is None or request_id != self.pending['request_id']:
            raise RuntimeError('Unmatched/repeated post-FD ARM reply')
        if now-self.pending['sent_ns'] >= 20_000_000:
            raise RuntimeError('Post-FD ARM reply20ms deadline')
        self.pending.update(reply_ns=now, success=success, message=message)
        if success:
            self.accepted = self.pending
        elif TRANSIENT not in message:
            raise RuntimeError('Post-FD ARM rejected: '+message)
        self.pending = None
        self.next_try = now+2_000_000

    def tick(self, now):
        if self.pending is not None and now-self.pending['sent_ns'] >= 20_000_000:
            raise RuntimeError('Post-FD ARM unknown outcome; no retry')
        if self.fd is not None and self.accepted is None and now >= self.fd+40_000_000:
            raise RuntimeError('Post-FD ARM fixed40ms deadline')


def closure_matched(states, compact_history):
    """The last State callback cannot outrun its raw acquisition at close."""
    for axis in (1, 2, 3):
        if axis not in states:
            return False
        stamp=round(states[axis][1]['feedback_receive_time']*1e9)
        if not any(abs(raw-stamp)<=3 for raw,received in compact_history.get(axis,())):
            return False
    return True


class Observer:
    def __init__(self, node, config):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rosidl_runtime_py.convert import message_to_ordereddict
        from dm_motor_interfaces.msg import MotorState, MotorRequest, MotorReply, MotorPositionObservation
        from can_bus.msg import Frame, TxFrame, Status
        self.node, self.c, self.convert, self.Request = node, config, message_to_ordereddict, MotorRequest
        self.events = EventPipe(sys.stdout.fileno())
        self.capture_drain = CaptureDrain()
        self.created = time.monotonic_ns()
        self.gates = {a: Gate() for a in AXES}
        self.states, self.latest_rx, self.counts = {}, {}, {a: 0 for a in (1, 2, 3)}
        self.bus = None
        self.rows, self.requests, self.errors, self.observations = [], [], [], {a: [] for a in AXES}
        self.subs, self.pubs, self.sequence = [], {}, 0
        self.ready_ns = self.finished_ns = None
        self.watch_ns = self.watch_sent_ns = None
        self.finish_kind = None
        self.last_heartbeat = 0
        self.compact_history = {a: deque() for a in (1, 2, 3)}
        self.ignored_replies = 0
        reliable = QoSProfile(depth=8192, reliability=ReliabilityPolicy.RELIABLE)
        best = QoSProfile(depth=8192, reliability=ReliabilityPolicy.BEST_EFFORT)
        for a in (1, 2, 3):
            prefix = config['namespace']+f'/motor_{a}/'
            self.subs.append(node.create_subscription(MotorState, prefix+'state', lambda v,a=a:self.receive('state',a,v), best))
            if a in AXES:
                self.pubs[a] = node.create_publisher(MotorRequest, prefix+'control', reliable)
                self.subs.append(node.create_subscription(MotorReply, prefix+'control_result', lambda v,a=a:self.receive('reply',a,v), reliable))
                self.subs.append(node.create_subscription(MotorPositionObservation, prefix+'disabled_position_observation', lambda v,a=a:self.receive('disabled_observation',a,v), best))
        for suffix, kind, typ in [('rx','wire_rx',Frame),('tx_observed','wire_tx',Frame),('tx','submission',TxFrame),('status','bus',Status)]:
            callback = lambda v,k=kind:self.receive(k,0,v)
            sub = node.create_subscription(typ, config['bus']+'/'+suffix, callback, reliable)
            self.subs.append(sub)
            if kind in ('wire_rx','wire_tx','submission'):
                self.capture_drain.add(sub, callback)

    def fail(self, reason):
        if reason not in self.errors:
            self.errors.append(reason)
            if len(self.errors) == 1:
                # Best effort before teardown; a stalled parent cannot block capture.
                self.events.send(dict(type='FAILURE', time_ns=time.monotonic_ns(),
                                      error=reason))

    def receive(self, kind, axis, msg):
        now = time.monotonic_ns()
        try:
            value = project(kind, msg, self.c['source'], self.convert)
            if value is None:
                self.ignored_replies += 1
                return
            self.rows.append(dict(kind=kind,axis=axis,host_ns=now,value=value))
            self._receive(kind, axis, value, now)
        except Exception as error:
            self.fail(repr(error))

    def idle(self, a, now):
        entry = self.states.get(a)
        if entry is None:
            return False
        stamp, s = entry
        return (now-stamp < 20_000_000 and s['phase'] == s['status'] == 0
                and not any(s[k] for k in ('target_active','task_active','active_source','control_owner','host_fault','device_fault'))
                and s['feedback_fresh'] and s['absolute_position_valid'] and 0 <= s['feedback_age'] < .02
                and s['simulated'] == self.c['private'])

    def _receive(self, kind, a, v, now):
        if kind == 'state':
            self.states[a] = (now, v)
            if self.watch_ns is not None:
                assert v['simulated'] == self.c['private'] and not v['host_fault'] and not v['device_fault'], 'Axis fault/backend changed'
                if a == 2:
                    assert self.idle(a,now), 'B must remain disabled'
                else:
                    g = self.gates[a]
                    if v['phase'] == 2 and v['status'] == 1 and v['target_active'] and v['active_source'] == self.c['active_sources'][str(a)]:
                        if g.fc is not None and g.fd is None:
                            g.active = round(v['feedback_receive_time']*1e9)
                    if g.accepted is not None:
                        assert self.idle(a,now), 'Accepted observer lost idle state'
        elif kind == 'reply' and a in AXES and v['client_id'] == self.c['source']:
            assert v['kind'] == 12, 'Observer reply kind changed'
            self.gates[a].reply(v['request_id'],now,v['success'],v['message'])
        elif kind == 'disabled_observation':
            assert v['source_id'] == self.c['source'], 'Unexpected disabled observation source'
            assert v['valid'] and not v['session_locked'] and v['bus_epoch'] == self.c['epoch'], 'Invalid disabled native observation'
            g = self.gates[a]
            # Native result and ARM reply are separate DDS topics: do not impose delivery order.
            assert g.attempts and g.fd is not None and v['tx_steady'] > g.fd and v['rx_steady'] > v['tx_steady'], 'Native observation lacks causal FD/request'
            self.observations[a].append(v)
        elif kind == 'bus':
            self.bus = (now,v)
            assert v['epoch'] == self.c['epoch'] and v['backend'] == ('sim' if self.c['private'] else 'serial'), 'Broker identity changed'
            assert dict(zip(v['client_names'],v['client_tokens'])) == self.c['tokens'], 'Broker tokens changed'
            assert v['ready'] and v['endpoint_ready'] and not any(v[k] for k in ('error','group_faults','client_errors','maintenance_owner','observer_dropped')), 'Broker unhealthy'
        elif kind in ('wire_tx','wire_rx'):
            d, stamp = v['data'], v['received_steady']
            if stamp < self.created or len(d) != 8:
                return
            if kind == 'wire_tx' and v['can_id'] in AXES:
                g = self.gates[v['can_id']]
                if d == [255]*7+[252]:
                    assert self.watch_ns is not None, 'ENABLE before WATCH qualification'
                    assert g.fc is None and g.fd is None, 'Repeated/restarted active episode'
                    g.fc = stamp
                elif d == [255]*7+[253]:
                    # Preserve the first actual FD; repeated emergency FD may follow.
                    g.fd = stamp if g.fd is None else g.fd
                else:
                    assert g.fd is None, 'MIT after actual FD'
            if kind == 'wire_rx' and v['can_id'] == 0 and d[0]&15 in (1,2,3) and not (d[1] == 0 and d[2] in (51,85,170)):
                a = d[0]&15
                if self.watch_ns is not None and a in self.latest_rx:
                    assert 0 < stamp-self.latest_rx[a] < 20_000_000, 'Compact feedback gap/regression'
                    assert 0 <= now-stamp < 20_000_000, 'Compact delivery20ms deadline'
                self.latest_rx[a] = stamp
                history = self.compact_history[a]
                history.append((stamp, now))
                while len(history) > 1 and history[1][0] < stamp-250_000_000:
                    history.popleft()
                self.counts[a] += 1
                if a in AXES and self.gates[a].fd is not None and stamp > self.gates[a].fd:
                    if self.gates[a].off_rx is not None:
                        assert d[0]>>4 == 0, 'Non-disabled feedback after confirmed off'
                    if d[0]>>4 == 0:
                        self.gates[a].off_rx = stamp
                if a == 2:
                    assert d[0]>>4 == 0, 'B enabled'

    def watch(self, sent_ns, now):
        assert self.ready_ns is not None and self.watch_ns is None, 'WATCH needs one READY'
        assert self.created <= sent_ns <= now and now-sent_ns < 20_000_000, 'WATCH command20ms deadline'
        assert not self.errors and all(self.idle(a, now) for a in (1, 2, 3)), 'WATCH needs fresh idle axes'
        assert all(g.fc is None and g.fd is None for g in self.gates.values()), 'WATCH after motor operation'
        for a in (1, 2, 3):
            history = list(self.compact_history[a])
            recent = [(stamp, received) for stamp, received in history if stamp >= now-200_000_000]
            assert history and history[0][0] <= now-200_000_000 and recent, 'WATCH needs200ms raw history'
            assert recent[0][0]-(now-200_000_000) < 20_000_000 and now-recent[-1][0] < 20_000_000, 'WATCH raw coverage'
            assert all(0 <= received-stamp < 20_000_000 for stamp, received in recent), 'WATCH raw delivery'
            assert all(0 < b[0]-a[0] < 20_000_000 for a, b in zip(recent, recent[1:])), 'WATCH raw gap'
        self.watch_sent_ns, self.watch_ns = sent_ns, now
        self.last_heartbeat = now
        self.events.send(dict(type='WATCHED', sent_ns=sent_ns, time_ns=now,
                              latest_rx=self.latest_rx), required=True)

    def tick(self):
        now = time.monotonic_ns()
        if self.errors:
            raise RuntimeError(self.errors)
        if self.ready_ns is None:
            assert now-self.created < 8_000_000_000, 'Observer startup8s deadline'
            if (self.bus is not None and all(self.idle(a,now) and self.counts[a] >= 100 for a in (1,2,3))
                    and all(p.get_subscription_count() for p in self.pubs.values())):
                self.ready_ns = now
                self.events.send(dict(type='READY',time_ns=now), required=True)
            return
        assert now-self.created < 48_000_000_000, 'Observer total48s deadline'
        if self.watch_ns is None:
            # Startup is explicitly unqualified. The parent cannot ENABLE
            # before WATCH, and its original fixed startup/ARM deadlines apply.
            assert now-self.created < 11_000_000_000, 'Observer WATCH11s deadline'
            return
        assert all(0 <= now-t < 20_000_000 for t in self.latest_rx.values()), 'Compact silence20ms deadline'
        for a,g in self.gates.items():
            g.tick(now)
            state_after_fd = (g.fd is not None and self.idle(a,now)
                              and round(self.states[a][1]['feedback_receive_time']*1e9) > g.fd)
            if g.eligible(now,state_after_fd):
                self.sequence += 1
                msg = self.Request(client_id=self.c['source'],request_id=self.sequence,valid_for=.05,kind=12,operation=1,duration=2.1,addresses=[80])
                msg.header.stamp = self.node.get_clock().now().to_msg()
                sent = time.monotonic_ns()
                g.sent(self.sequence,sent)
                self.requests.append(dict(axis=a,sent_ns=sent,value=self.convert(msg)))
                self.pubs[a].publish(msg)
        if all(g.accepted is not None for g in self.gates.values()):
            end = max(g.accepted['reply_ns'] for g in self.gates.values())+2_200_000_000
            if now >= end:
                assert all(len(v)>=150 for v in self.observations.values()), 'Incomplete native coast interval'
                assert all(self.idle(a,now) for a in (1,2,3)), 'Final state not idle'
                assert now < end+20_000_000, 'Final State/raw drain20ms deadline'
                if closure_matched(self.states,self.compact_history):
                    self.finished_ns = now
                    self.finish_kind = 'post_fd_native'
        if now-self.last_heartbeat >= 5_000_000:
            self.events.heartbeat(now, self.latest_rx)
            # Bound attempts too: never spin or queue a stale notification.
            self.last_heartbeat = now

    def finish_idle(self, now):
        """Close an unenabled startup probe; never truncate an active/coast episode."""
        assert self.watch_ns is not None and not self.errors, 'Idle finish needs qualified WATCH'
        assert all(g.fc is None and not g.attempts for g in self.gates.values()), 'Idle finish after ENABLE/read request'
        assert all(self.idle(a, now) for a in (1, 2, 3)), 'Idle finish needs fresh disabled axes'
        assert all(0 <= now-t < 20_000_000 for t in self.latest_rx.values()), 'Idle finish raw freshness'
        self.finished_ns, self.finish_kind = now, 'unenabled_startup'

    def result(self):
        return dict(configuration=self.c,source=ref(__file__),created_ns=self.created,ready_ns=self.ready_ns,finished_ns=self.finished_ns,
                    watch_ns=self.watch_ns,watch_sent_ns=self.watch_sent_ns,
                    finish_kind=self.finish_kind,
                    event_channel=self.events.snapshot(),
                    capture_drain=self.capture_drain.report(),
                    capture_drain_source=ref(Path(__file__).with_name('post_stop_capture_drain.py')),
                    event_channel_source=ref(Path(__file__).with_name('post_stop_events.py')),
                    ignored_foreign_replies=self.ignored_replies,state_fields=STATE_FIELDS,
                    gates={str(a):vars(g) for a,g in self.gates.items()},requests=self.requests,errors=self.errors,
                    observations={str(a):len(v) for a,v in self.observations.items()},no_motor_operation_or_target_api=True)


def main(config,out):
    assert config['private'] in (True,False) and not os.environ.get('LD_PRELOAD')
    if config.get('private_protocol_fixture') is True:
        assert config['private'] is False and config['hardware_admission'] is False
        from private_udp_transport import require_private_loopback
        require_private_loopback()
        assert config['namespace'] == '' and config['bus'] == '/can/main'
    elif config['private']:
        assert os.environ.get('ROS_DOMAIN_ID') == '217' and config['namespace'].startswith('/disabled_obs177_')
    else:
        assert os.environ.get('ROS_DOMAIN_ID','0') == '0' and config['namespace'] == '' and config['bus'] == '/can/main'
        assert config['core']
        for item in config['core']:
            proc = Path('/proc',str(item['pid']))
            stat = proc.joinpath('stat').read_text().rsplit(')',1)[1].split()
            assert stat[0]!='Z' and int(stat[19]) == int(item['start_ticks'])
            assert ref(proc/'exe')['sha256'] == item['program_sha256']
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    rclpy.init()
    node = Node('post_stop_native179',enable_rosout=False,start_parameter_services=False)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    obs = Observer(node,config)
    error = None
    ready_written = False
    failure_snapshot = None
    gc_was_enabled = gc.isenabled()
    gc.disable()  # Finite capture; collect cycles after timing-critical observation.
    pending = b''
    os.set_blocking(sys.stdin.fileno(), False)
    try:
        while obs.finished_ns is None:
            executor.spin_once(timeout_sec=.0005)
            obs.capture_drain.drain(True)
            try:
                data = os.read(sys.stdin.fileno(), 4096)
            except BlockingIOError:
                data = None
            if data is not None:
                assert data, 'Parent command pipe EOF'
                pending += data
                assert len(pending) < 4096, 'Oversized observer command'
                while b'\n' in pending:
                    line, pending = pending.split(b'\n', 1)
                    fields = line.decode().split()
                    if fields == ['FINISH_IDLE']:
                        obs.finish_idle(time.monotonic_ns())
                    else:
                        assert len(fields) == 2 and fields[0] == 'WATCH', 'Unknown observer command'
                        obs.watch(int(fields[1]), time.monotonic_ns())
            if obs.finished_ns is not None:
                break
            obs.tick()
            if obs.ready_ns is not None and not ready_written:
                write(out/'READY.json',dict(ready_ns=obs.ready_ns,configuration=config))
                ready_written = True
    except BaseException as exc:
        error = repr(exc)
        obs.fail(error)
        failure_snapshot = dict(host_ns=time.monotonic_ns(),latest_compact_rx=dict(obs.latest_rx))
        # Do not retry unknown outcomes. Every possible accepted interval has
        # its own nonrenewable 2.1s driver deadline, including observer death.
    finally:
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        if gc_was_enabled:
            gc.enable()
        with (out/'records.jsonl').open('x') as stream:
            for row in obs.rows:
                stream.write(json.dumps(row,separators=(',',':'),allow_nan=False)+'\n')
        result = dict(obs.result(),completed=error is None,error=error,failure_snapshot=failure_snapshot,
                      records=ref(out/'records.jsonl'),hardware_admission=False)
        write(out/'RESULT.json',result)
    obs.events.send(dict(type='DONE',completed=error is None,error=error,observations=result['observations']))
    write(out/'EVENT-CHANNEL-CLOSURE.json',dict(result=ref(out/'RESULT.json'),
                                             event_channel=obs.events.snapshot()))
    return int(error is not None)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--config',required=True)
    parser.add_argument('--output',required=True)
    args = parser.parse_args()
    folder = Path(args.output)
    folder.mkdir()
    raise SystemExit(main(json.loads(Path(args.config).read_text()),folder))
