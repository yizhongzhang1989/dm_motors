"""Finite C task10 identification owner and independent monitor, built on the neutral pilot.

The driver owns the diagnostic decisions. This process only starts the exact
0.9-second diagnostic task, maintains A's fixed hold, observes, and stops on violations.
"""
import argparse
import collections
import hashlib
import json
import math
import os
from pathlib import Path
import re
import struct
import time

import neutral_recovery_worker as base
from dm_motor_interfaces.msg import (MotorTask, MotorTaskEvent, MotorReply,
    MotorPositionObservation, MotorOutputPositionObservation)
from std_msgs.msg import Float64MultiArray

CLIENT = 'finite_identification_owner'


class TimedPublisher:
    def __init__(self, publisher, record, label):
        self.publisher, self.record, self.label = publisher, record, label
        self.sequence = 0

    def get_subscription_count(self):
        return self.publisher.get_subscription_count()

    def publish(self, msg):
        self.sequence += 1
        start = time.monotonic_ns()
        self.record('publish_begin', stream=self.label, sequence=self.sequence, started=start)
        self.publisher.publish(msg)
        self.record('publish_end', stream=self.label, sequence=self.sequence,
                    started=start, elapsed_ns=time.monotonic_ns() - start)


def allowed(msg, armed_at):
    if base.permitted_tx(msg):
        return True
    f, d = msg.frame, bytes(msg.frame.data)
    if (f.can_id != 3 or f.length != 8 or len(d) != 8 or f.channel
            or any((f.fd, f.brs, f.extended, f.rtr, f.error))
            or d[:5] != bytes.fromhex('7fff7ff000')):
        return False
    kd = (d[5] << 4) | (d[6] >> 4)
    ff = ((d[6] & 15) << 8) | d[7]
    baseline = math.floor(2047.5 + 2.5 * kd * 5 / 4095 + .5)
    if not 164 <= kd <= 491 or not 0 <= baseline - ff <= 72:
        return False
    if ff != baseline and (not armed_at or msg.send_completed_steady < armed_at):
        return False
    c = msg.context
    return (msg.origin == 0 and c.present and c.source_id == CLIENT
            and c.publisher_id == 'driver-native-identification' and c.lifecycle > 0
            and c.source_sequence > 0 and c.accepted_steady > 0)


def position_observation_sample(msg, rid):
    return dict(axis=msg.motor_id, rid=rid, state=msg.state, valid=msg.valid,
                locked=msg.session_locked, id=msg.observation_id,
                epoch=msg.observation_epoch, bus_epoch=msg.bus_epoch,
                source=msg.source_id, task=msg.task_id,
                requested=msg.requested_steady, tx=msg.tx_steady,
                rx=msg.rx_steady, completed=msg.completed_steady,
                device_sample_time_known=msg.device_sample_time_known,
                value=msg.native_position if rid == 80 else msg.output_position,
                raw=msg.raw_value)


class IdentificationWorker(base.Worker):
    def __init__(self, plan, role):
        self.cpu_started = time.thread_time_ns()
        self.wall_started = time.monotonic_ns()
        self.armed_at = 0
        self.decisions, self.task_events, self.replies = [], [], []
        self.task_requested = 0
        self.task_request_id = 0
        self.raw_envelope = None
        self.last_health = None
        self.pre_go_last = 0
        self.pre_go_since = 0
        self.pre_go_ready = None
        self.endpoints_recorded = False
        self.recent_native = {i: collections.deque(maxlen=128) for i in (1, 2, 3)}
        self.off_anchor = 0
        self.off_stats = {i: dict(first=0, last=0, count=0, max_gap=0) for i in (1, 2, 3)}
        self.tail_complete = False
        self.refresh_future = None
        self.last_refresh = 0
        self.refresh_count = 0
        self.completion_reason = ''
        super().__init__(plan, role)
        q = base.QoSProfile(depth=2048, reliability=base.ReliabilityPolicy.RELIABLE)
        space = plan['namespace']
        self.subs += [
            self.node.create_subscription(Float64MultiArray, space + '/motor_3/native_adaptive_trace', self.decision, q),
            self.node.create_subscription(MotorTaskEvent, space + '/motor_3/task_events', self.task_event, q),
            self.node.create_subscription(MotorReply, space + '/motor_3/control_result', self.reply, q)]
        self.position_subscriptions = []
        if role == 'monitor' and plan.get('record_position_observation', False):
            telemetry = base.QoSProfile(depth=64, reliability=base.ReliabilityPolicy.BEST_EFFORT)
            for axis in (1, 3):
                for rid, kind, topic in ((80, MotorPositionObservation, 'position_observation'),
                                         (81, MotorOutputPositionObservation, 'output_position_observation')):
                    sub = self.node.create_subscription(
                        kind, space + f'/motor_{axis}/' + topic,
                        lambda msg, rid=rid: self.record(
                            'position_observation', sample=position_observation_sample(msg, rid)), telemetry)
                    self.position_subscriptions.append(sub)
                    self.subs.append(sub)
        self.hb = TimedPublisher(self.hb, self.record, 'heartbeat')
        if role == 'owner':
            self.targets[1] = TimedPublisher(self.targets[1], self.record, 'A_setpoint')
            for i in (1, 3):
                self.control[i] = TimedPublisher(self.control[i], self.record, f'control_{i}')

    def pump(self):
        # A stream of ready DDS callbacks must not turn this realtime worker
        # into a busy loop. Relinquish CPU between bounded callback batches.
        time.sleep(.00025)
        base.rclpy.spin_once(self.node, timeout_sec=.0002)
        # Service every status/task stream as well as high-rate wire streams.
        # Keep the same128-message bound, rather than allowing old status queues
        # to survive repeated wire-only drains and starve the heartbeat gate.
        for sub in self.subs[2:] + self.subs[:2]:
            for _ in range(128):
                with sub.handle:
                    item = sub.handle.take_message(sub.msg_type, sub.raw)
                if item is None:
                    break
                sub.callback(item[0])
            else:
                raise RuntimeError('Observer queue drain bound exceeded: ' + sub.topic_name)
        self.tail_tick(time.monotonic_ns())
        if self.go is None:
            self.pre_go_tick(time.monotonic_ns())

    def pre_go_tick(self, now):
        # Discovery and the independent B stream must settle before the existing
        # active setup timer starts. This path never publishes a ROS message.
        if now - self.pre_go_last < 10000000:
            return
        self.pre_go_last = now
        endpoints = (self.endpoints_ready() if self.role == 'owner' else
                     self.hb.get_subscription_count() > 0 and self.ready_pub.get_subscription_count() > 0)
        position_publishers = {sub.topic_name: self.node.count_publishers(sub.topic_name)
                               for sub in self.position_subscriptions}
        endpoints = endpoints and all(count == 1 for count in position_publishers.values())
        now = time.monotonic_ns()
        ready = bool(endpoints and self.fresh(now) and self.status.ready
                     and self.recovery and self.recovery[3] == 0
                     and all(v['status'] == 0 for v in self.latest.values()))
        if ready:
            if not self.pre_go_since:
                self.pre_go_since = now
        else:
            self.pre_go_since = 0
        proof = dict(version=1, pid=os.getpid(), role=self.role, epoch=self.epoch,
                     source=self.p['source']['sha256'], observed_ns=now,
                     ready=ready and now - self.pre_go_since >= 50000000,
                     stable_since_ns=self.pre_go_since, endpoints=bool(endpoints),
                     position_publishers=position_publishers,
                     native_ages_ns={str(i): now - v['ns'] for i, v in self.latest.items()},
                     B_receive_age_ns=now - int(self.bstate.feedback_receive_time * 1e9) if self.bstate else None,
                     B_callback_age_ns=now - self.b_at if self.bstate else None,
                     bus_age_ns=now - self.bus_at if self.status else None)
        temporary = self.output / (self.role + '-PRE-GO.tmp')
        temporary.write_text(json.dumps(proof))
        os.replace(temporary, self.output / (self.role + '-PRE-GO.json'))
        if proof['ready'] != self.pre_go_ready:
            self.pre_go_ready = proof['ready']
            self.record('pre_go_readiness', **proof)

    def record(self, kind, **values):
        if kind == 'native':
            values['envelope'] = self.raw_envelope
        super().record(kind, **values)

    def raw(self, msg):
        self.raw_envelope = dict(id=msg.can_id, length=msg.length, channel=msg.channel,
                                 fd=msg.fd, brs=msg.brs, extended=msg.extended,
                                 rtr=msg.rtr, error=msg.error)
        try:
            super().raw(msg)
            data = bytes(msg.data)
            if data[0] in (1, 3) and data[1:4] == bytes([0, 0x33, 81]):
                value = struct.unpack('<f', data[4:])[0]
                if not math.isfinite(value):
                    raise ValueError('Nonfinite output encoder register reply')
                self.record('output_register_reply', axis=data[0], data=data.hex(),
                            ns=msg.received_steady, value=value,
                            raw_word=struct.unpack('<I', data[4:])[0],
                            envelope=self.raw_envelope, sensor='output_encoder',
                            device_sample_time_known=False)
            if data[0] in (1, 3) and data[1:4] == bytes([0, 0x33, 80]):
                value = struct.unpack('<f', data[4:])[0]
                if not math.isfinite(value):
                    raise ValueError('Nonfinite motor encoder register reply')
                self.record('motor_register_reply', axis=data[0], data=data.hex(),
                            ns=msg.received_steady, value=value,
                            raw_word=struct.unpack('<I', data[4:])[0],
                            envelope=self.raw_envelope, sensor='motor_encoder',
                            device_sample_time_known=False)
            axis = data[0] & 15
            n = self.latest.get(axis)
            if n and n['ns'] == msg.received_steady:
                self.recent_native[axis].append((n['ns'], n['status']))
                if self.off_anchor:
                    self.off_sample(axis, n['ns'], n['status'])
        except ValueError:
            try:
                self.record('rejected_rx', envelope=self.raw_envelope,
                            data=bytes(msg.data).hex(), ns=msg.received_steady)
            except (OSError, RuntimeError):
                pass
            raise

    def tx(self, msg):
        if msg.epoch != self.epoch or not allowed(msg, self.armed_at):
            raise ValueError('Adaptive wire command outside pinned task envelope')
        f, c = msg.frame, msg.context
        d = bytes(f.data).hex()
        if f.can_id == 3 and msg.origin == 0 and d != 'fffffffffffffffc':
            expected = self.p['tokens'][self.p['namespace'] + '/motor_3/motor_controller']
            if msg.token != expected:
                raise ValueError('C task wire token mismatch')
        self.record('tx', id=f.can_id, data=d, origin=msg.origin, token=msg.token,
                    ns=msg.send_completed_steady, started=msg.send_started_steady,
                    submitted=msg.submitted_steady, dispatch=msg.dispatch_id,
                    envelope=dict(length=f.length, channel=f.channel, fd=f.fd,
                                  brs=f.brs, extended=f.extended, rtr=f.rtr, error=f.error),
                    context=dict(present=c.present, source=c.source_id, publisher=c.publisher_id,
                                 lifecycle=c.lifecycle, sequence=c.source_sequence,
                                 accepted=c.accepted_steady, valid_until=c.valid_until_steady))
        if d == 'fffffffffffffffd' and self.go and msg.send_completed_steady > self.go['at']:
            self.off_after[f.can_id & 255] = msg.send_completed_steady

    def recovery_status(self, msg):
        super().recovery_status(msg)
        if self.recovery[3] == 1 and not self.armed_at:
            self.armed_at = self.recovery[2]
        if self.recovery[7] and not self.off_anchor:
            self.off_anchor = self.recovery[7]
            for axis, samples in self.recent_native.items():
                for ns, status in samples:
                    self.off_sample(axis, ns, status)
        elif self.off_anchor and self.recovery[7] != self.off_anchor:
            raise ValueError('Broker A-stop reference changed')

    def off_sample(self, axis, ns, status):
        if ns <= self.off_anchor:
            return
        s = self.off_stats[axis]
        if not s['first']:
            if status != 0:
                return
            if ns - self.off_anchor >= 20000000:
                raise ValueError('Raw disable confirmation exceeds20ms')
            s.update(first=ns, last=ns, count=1)
            return
        if status != 0 or ns <= s['last']:
            raise ValueError('Disabled observation changed state or time order')
        s['max_gap'] = max(s['max_gap'], ns - s['last'])
        s['last'] = ns
        s['count'] += 1

    def tail_tick(self, now):
        if (self.role != 'monitor' or not self.recovery or self.recovery[3] != 7
                or self.status is None or self.status.ready or self.tail_complete):
            return
        if not self.completion_reason:
            self.completion_reason = self.status.error
            self.record('native_tail_begin', A_stop=self.off_anchor,
                        reason_before_refresh=self.completion_reason)
        if self.refresh_future is not None and self.refresh_future.done():
            reply = self.refresh_future.result()
            self.record('disabled_refresh_reply', success=reply.success, message=reply.message)
            if not reply.success or 'submitted 12 registered STOP frames' not in reply.message:
                raise RuntimeError('Disabled observation STOP refresh failed')
            self.refresh_future = None
        if any(s['max_gap'] >= 20000000 for s in self.off_stats.values()):
            raise RuntimeError('Five-second raw disabled observation has a20ms gap')
        first = max(s['first'] for s in self.off_stats.values())
        ready = all(s['first'] and 0 <= now - s['last'] < 20000000
                    and s['last'] - first >= 5000000000 for s in self.off_stats.values())
        if ready and self.refresh_future is None:
            self.tail_complete = True
            self.record('native_tail_complete', joint_first_disabled=first,
                        statistics=self.off_stats, refresh_count=self.refresh_count)
            return
        if not self.off_anchor or now - self.off_anchor >= 5300000000:
            raise RuntimeError('Finite five-second observation deadline expired')
        if now - self.last_refresh >= 5000000 and self.refresh_future is None:
            if not self.stop_client.service_is_ready():
                raise RuntimeError('Disabled STOP refresh service unavailable')
            self.last_refresh = now
            self.refresh_count += 1
            self.refresh_future = self.stop_client.call_async(base.Trigger.Request())
            self.record('disabled_refresh_requested', sequence=self.refresh_count)

    def disabled(self):
        native = super().disabled()
        if self.role == 'monitor' and self.recovery and self.recovery[3] == 7:
            return native and self.tail_complete
        return native

    def activity_expired(self, now):
        # The15s active deadline is unchanged. Only a latched, natively disabled
        # monitor can use its remaining absolute lifetime for the finite tail.
        if (self.role == 'monitor' and self.recovery and self.recovery[3] == 7
                and self.status is not None and not self.status.ready
                and base.Worker.disabled(self) and self.off_anchor
                and now - self.off_anchor < 5300000000):
            return False
        return super().activity_expired(now)

    def fresh(self, now):
        ready = super().fresh(now)
        if ready != self.last_health:
            self.last_health = ready
            self.record('health', ready=bool(ready),
                        native_ages_ns={str(i): now - v['ns'] for i, v in self.latest.items()},
                        B_age_ns=now - int(self.bstate.feedback_receive_time * 1e9) if self.bstate else None,
                        B_callback_age_ns=now - self.b_at, bus_age_ns=now - self.bus_at,
                        broker_phase=self.recovery[3] if self.recovery else None)
        return ready

    def endpoints_ready(self):
        if not all(p.get_subscription_count() > 0 for p in (self.control[1], self.control[3], self.targets[1], self.hb)):
            return False
        for i in (1, 3):
            namespace = self.p['namespace'] + f'/motor_{i}'
            if not any(x.node_name == 'motor_controller' and x.node_namespace == namespace
                       for x in self.node.get_subscriptions_info_by_topic(namespace + '/control')):
                return False
        for suffix in ('task_events', 'control_result', 'native_adaptive_trace'):
            if self.node.count_publishers(self.p['namespace'] + '/motor_3/' + suffix) != 1:
                return False
        if not self.endpoints_recorded:
            self.record('control_endpoints_ready', axes=[1, 3], task_observers=True)
            self.endpoints_recorded = True
        return True

    def decision(self, msg):
        d = list(msg.data)
        if (msg.layout.dim or msg.layout.data_offset or len(d) != 12
                or not all(math.isfinite(x) for x in d)):
            raise ValueError('Malformed native decision trace')
        if d[0] != len(self.decisions) or int(d[8]) != d[8] or not d[8] in (0, 1, 4, 5, 6):
            raise ValueError('Missing or invalid native decision sequence')
        if (not 0 <= d[9] <= .35 + 1e-12 or int(d[10]) != d[10] or not 164 <= d[10] <= 491
                or int(d[11]) != d[11] or d[11] != math.floor(2047.5 + 2.5 * d[10] * 5 / 4095 + .5)
                - math.floor(d[9] * 4095 / 20 + .5)):
            raise ValueError('Native decision exceeds fixed policy code range')
        if d[1] * 1e9 > time.monotonic_ns() or any(not 0 <= d[1] - d[j] <= .004 for j in (2, 5)):
            raise ValueError('Native decision uses invalid acquisition time')
        self.decisions.append(d)
        self.record('adaptive_decision', data=d)

    def task_event(self, msg):
        if msg.client_id != CLIENT:
            return
        row = dict(client=msg.client_id, task_id=msg.task_id, state=msg.state,
                   success=msg.result.success, message=msg.result.message)
        self.task_events.append(row)
        self.record('task_event', **row)

    def reply(self, msg):
        if msg.client_id != CLIENT:
            return
        row = dict(client=msg.client_id, request_id=msg.request_id, request_kind=msg.kind,
                   success=msg.success, state=msg.state, message=msg.message)
        self.replies.append(row)
        self.record('control_reply', **row)
        if self.role == 'owner' and msg.kind == 7 and msg.request_id == self.task_request_id and not msg.success:
            self.stop('Finite C task rejected: ' + msg.message)

    def request_task(self, now):
        self.req += 1
        self.task_request_id = self.req
        request = base.MotorRequest(client_id=CLIENT, request_id=self.req, kind=7, valid_for=.5,
                                    task=MotorTask(kind=10, duration=.9, target=base.MotorTarget(mode=1)))
        request.header.stamp = self.node.get_clock().now().to_msg()
        self.control[3].publish(request)
        self.task_requested = now
        self.record('task_requested', client=CLIENT, request_id=self.req, task_kind=10, duration=.9)

    def owner(self, now):
        phase = self.recovery[3] if self.recovery else 0
        if phase >= 2 or (self.status is not None and not self.status.ready):
            self.holds.clear()
            return
        if self.stage == 'waiting':
            if (self.endpoints_ready() and self.fresh(now) and self.status.ready and self.monitor and self.monitor[3]
                    and now - self.monitor[2] < 20000000 and self.supervision and self.supervision[5]
                    and all(v['status'] == 0 for v in self.latest.values())):
                self.operation(1, 1)
                self.change('enable_A', now)
        elif self.stage == 'enable_A' and self.latest[1]['status'] == 1:
            self.holds.add(1)
            self.change('hold_A', now)
        elif self.stage == 'hold_A' and now - self.stage_at >= 20000000:
            self.operation(3, 1)
            self.change('enable_C', now)
        elif self.stage == 'enable_C' and self.latest[3]['status'] == 1:
            self.change('task_gate', now)
        elif self.stage == 'task_gate':
            if now - self.stage_at >= 20000000:
                self.stop('Fresh native feedback not available for task request within20ms')
            elif all(self.latest[i]['status'] == 1 and 0 <= now - self.latest[i]['ns'] < 2000000 for i in (1, 3)):
                self.request_task(now)
                self.change('task', now)
        elif self.stage == 'task':
            if phase == 1:
                self.armed_once = True
            elif now - self.task_requested >= 100000000:
                self.stop('C task startup did not reach broker arm within100ms')
            if self.task_events and self.task_events[-1]['state'] in (2, 3, 4):
                self.stop('C task ended without broker terminal recovery')
        if not self.task_requested and now - self.go['at'] >= 2000000000:
            self.stop('Finite enable/setup deadline expired')
        if not self.error:
            self.setpoints(now)  # A only. C commands belong exclusively to task10.

    def run(self):
        result = super().run()
        result.update(task_events=self.task_events, control_replies=self.replies,
                      task_requested=self.task_requested, decisions=len(self.decisions),
                      phases=list(dict.fromkeys(int(x[8]) for x in self.decisions)),
                      main_cpu_seconds=(time.thread_time_ns() - self.cpu_started) * 1e-9,
                      worker_wall_seconds=(time.monotonic_ns() - self.wall_started) * 1e-9,
                      full_native_disabled_tail=self.tail_complete, disabled_statistics=self.off_stats,
                      disabled_refreshes=self.refresh_count,
                      broker_reason_before_observation_refresh=self.completion_reason)
        result['native_task_success'] = any(x['state'] == 2 and x['success'] for x in self.task_events)
        result['normal_identification_contract'] = bool(result['native_task_success'] and result['phases'] == [0, 1, 4, 5]
                                                and result['disabled_confirmed'] and not result['error']
                                                and (self.role != 'monitor' or self.tail_complete))
        result['normal_motion_contract'] = False
        result['scope'] = 'Finite low-speed identification only; moving release and bilateral usability are not qualified.'
        path = self.output / (self.role + '-RESULT.json')
        path.rename(self.output / (self.role + '-BASE-RESULT.json'))
        path.write_text(json.dumps(result, indent=2))
        return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--plan', required=True)
    parser.add_argument('--role', choices=('owner', 'monitor'), required=True)
    args = parser.parse_args()
    plan = json.loads(Path(args.plan).read_text())
    for ref, path in ((plan['source'], __file__), (plan['base_worker'], base.__file__)):
        if str(Path(ref['path']).resolve()) != str(Path(path).resolve()) or hashlib.sha256(Path(path).read_bytes()).hexdigest() != ref['sha256']:
            raise ValueError('Adaptive/base worker source pin changed')
    if base.read_ref(plan['environment']) != dict(os.environ) or os.environ['ROS_DOMAIN_ID'] != str(plan['domain']):
        raise ValueError('Worker environment differs from plan')
    if plan['domain'] == 0:
        binding = base.read_ref(plan['binding'])
        if (plan['bus'] != '/can/main' or plan['namespace'] != '' or binding['epoch'] != plan['epoch']
                or binding['tokens'] != plan['tokens'] or base.read_ref(binding['manifest']) != base.read_ref(plan['manifest'])):
            raise ValueError('Actual task endpoint/binding changed')
    elif plan['domain'] != 209 or not re.fullmatch(r'/dwell_relative_private418_\d+_\d+_\d+/can', plan['bus']):
        raise ValueError('Wrong isolated task endpoint')
    if not 0 < plan['deadline_ns'] - time.monotonic_ns() <= 30000000000:
        raise ValueError('Invalid finite task worker lifetime')
    base.rclpy.init()
    try:
        result = IdentificationWorker(plan, args.role).run()
    finally:
        base.rclpy.shutdown()
    raise SystemExit(0 if result['disabled_confirmed'] and not result['error'] else 1)


if __name__ == '__main__':
    main()
