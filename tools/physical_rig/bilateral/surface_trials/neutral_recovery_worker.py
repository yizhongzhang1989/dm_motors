"""Finite neutral owner or independent monitor for the native recovery pilot.

Both roles consume original raw acquisition times. The monitor has no enable
or setpoint publisher. The only commanded codes are A819/2050 and C164/2048.
The installed broker remains responsible for the bounded recovery sequence.
"""
import argparse
import collections
import gc
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from can_bus.msg import Frame, Status, TxCompletion
from dm_motor_interfaces.msg import MotorState, MotorRequest, MotorSetpoint, MotorTarget
from std_msgs.msg import UInt64MultiArray
from std_srvs.srv import Trigger

BIN = 25.0 / 65535
B_FACES = (-334.6834718193886, -328.99126610741183)


def read_ref(ref):
    data = Path(ref['path']).read_bytes()
    if hashlib.sha256(data).hexdigest() != ref['sha256']:
        raise ValueError('Changed input: ' + ref['path'])
    return json.loads(data)


def native(msg):
    d = bytes(msg.data)
    if (msg.can_id != 0 or msg.length != 8 or len(d) != 8 or msg.channel
            or any((msg.fd, msg.brs, msg.extended, msg.rtr, msg.error))):
        raise ValueError('Invalid raw feedback envelope')
    if d[0] in (1, 2, 3) and d[1] == 0 and d[2] in (0x33, 0x55, 0xAA):
        return None
    axis, status = d[0] & 15, d[0] >> 4
    if axis not in (1, 2, 3) or status not in ((0,) if axis == 2 else (0, 1)):
        raise ValueError('Unexpected active B or native motor fault')
    return dict(axis=axis, status=status, ns=msg.received_steady, data=d.hex(),
                q=((d[1] << 8) | d[2]) * 25 / 65535 - 12.5,
                v=((d[3] << 4) | (d[4] >> 4)) * 100 / 4095 - 50,
                tau=(((d[4] & 15) << 8) | d[5]) * 20 / 4095 - 10,
                temperature=max(d[6], d[7]))


def permitted_tx(msg):
    f, d = msg.frame, bytes(msg.frame.data)
    if (f.length != 8 or len(d) != 8 or f.channel
            or any((f.fd, f.brs, f.extended, f.rtr, f.error))):
        return False
    if f.can_id == 2047:
        return (d[0] in (1, 2, 3) and d[1] == 0 and
                ((d[2] == 0xCC and d[3:] == bytes(5)) or
                 (d[2] == 0x33 and d[3] in (7, 9, 10, 21, 22, 23, 32, 80, 81)
                  and d[4:] == bytes(4))))
    if f.can_id in {i + 256 * j for i in (1, 2, 3) for j in range(4)}:
        if d == bytes([255] * 7 + [253]):
            return True
    if f.can_id not in (1, 3):
        return False
    return d in (bytes([255] * 7 + [252]), bytes.fromhex('7fff7ff0000007ff'),
                 bytes.fromhex('7fff7ff000333802' if f.can_id == 1 else '7fff7ff0000a4800'))


class Worker:
    def __init__(self, plan, role):
        self.p, self.role = plan, role
        self.epoch = plan['epoch']
        self.output = Path(plan['output'])
        self.logfile = (self.output / (role + '.jsonl')).open('x', buffering=65536)
        self.node = rclpy.create_node('neutral_' + role, namespace=plan['namespace'],
                                     enable_rosout=False, start_parameter_services=False)
        self.latest, self.history = {}, {i: collections.deque(maxlen=64) for i in (1, 2, 3)}
        self.status, self.bstate, self.recovery, self.supervision = None, None, None, None
        self.bus_at = self.b_at = 0
        self.monitor = None
        self.seq = self.req = self.rseq = 0
        self.target_seq = {1: 0, 3: 0}
        self.last_hb = self.last_target = self.last_ready = 0
        self.stop_at = self.stop_sent = self.terminal_at = 0
        self.stop_future = None
        self.off_after = {}
        self.error, self.stage = '', 'waiting'
        self.stage_at = self.arm_at = self.c_brake_first = self.c_brake_last = 0
        self.armed_once = self.normal_requested = False
        self.holds = set()
        self.go = None
        self.count = 0
        self.requested_signal = False
        best = QoSProfile(depth=4096, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable = QoSProfile(depth=128, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=16, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        bus = plan['bus']
        self.subs = []
        self.raw_sub = self.node.create_subscription(Frame, bus + '/rx', self.raw, best)
        self.tx_sub = self.node.create_subscription(TxCompletion, bus + '/tx_completed', self.tx, best)
        self.subs += [self.raw_sub, self.tx_sub]
        self.subs += [self.node.create_subscription(Status, bus + '/status', self.bus_status, latched),
                      self.node.create_subscription(MotorState, plan['namespace'] + '/motor_2/state', self.b_state, reliable),
                      self.node.create_subscription(UInt64MultiArray, bus + '/finite_recovery_status', self.recovery_status, reliable),
                      self.node.create_subscription(UInt64MultiArray, bus + '/supervision_status', self.supervision_status, reliable)]
        self.hb = self.node.create_publisher(UInt64MultiArray, bus + '/supervision_' + role, 1)
        self.stop_client = self.node.create_client(Trigger, bus + '/emergency_stop')
        self.ready_topic = plan['namespace'] + '/neutral_monitor_status'
        if role == 'monitor':
            self.ready_pub = self.node.create_publisher(UInt64MultiArray, self.ready_topic, 1)
        else:
            self.subs.append(self.node.create_subscription(UInt64MultiArray, self.ready_topic, self.monitor_status, reliable))
            self.recovery_pub = self.node.create_publisher(UInt64MultiArray, bus + '/finite_recovery_request', 16)
            self.control = {i: self.node.create_publisher(MotorRequest, plan['namespace'] + f'/motor_{i}/control', 16) for i in (1, 3)}
            self.targets = {i: self.node.create_publisher(MotorSetpoint, plan['namespace'] + f'/motor_{i}/setpoint', QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT)) for i in (1, 3)}

    def record(self, kind, **values):
        self.count += 1
        if self.count > 200000:
            raise RuntimeError('Finite recording capacity exceeded')
        self.logfile.write(json.dumps(dict(kind=kind, at=time.monotonic_ns(), **values), separators=(',', ':')) + '\n')

    def raw(self, msg):
        n = native(msg)
        if n is None:
            return
        now = time.monotonic_ns()
        i = n['axis']
        old = self.latest.get(i)
        if not 0 < n['ns'] <= now or (old and n['ns'] <= old['ns']):
            raise ValueError('Native acquisition time is not strictly increasing')
        delta = (n['q'] - self.p['anchors'][str(i)]['native'] + 12.5) % 25 - 12.5
        if (abs(delta) > (.2 if i == 2 else .015) or abs(n['v']) > (.5 if i == 2 else .1)
                or abs(n['tau']) > .8 or n['temperature'] >= (48 if i == 3 else 50)):
            raise ValueError('Native physical guard exceeded: ' + repr(n))
        if i == 2:
            absolute = self.p['anchors']['2']['absolute'] + delta
            if min(absolute - BIN - B_FACES[0], B_FACES[1] - absolute - BIN) < .15:
                raise ValueError('B raw absolute face reserve lost')
        self.record('native', **n)
        self.latest[i] = n
        if n['status'] != 1 or (old and n['ns'] - old['ns'] >= 4000000):
            self.history[i].clear()
        self.history[i].append(n)

    def tx(self, msg):
        if not permitted_tx(msg) or msg.epoch != self.epoch:
            raise ValueError('Unexpected wire command or epoch')
        d = bytes(msg.frame.data).hex()
        self.record('tx', id=msg.frame.can_id, data=d, origin=msg.origin,
                    token=msg.token, ns=msg.send_completed_steady,
                    started=msg.send_started_steady, submitted=msg.submitted_steady,
                    dispatch=msg.dispatch_id)
        if d == 'fffffffffffffffd' and self.go and msg.send_completed_steady > self.go['at']:
            self.off_after[msg.frame.can_id & 255] = msg.send_completed_steady
        if self.role != 'owner' or not self.arm_at or msg.frame.can_id != 3:
            return
        ns = msg.send_completed_steady
        if ns < self.arm_at:
            return
        if d != '7fff7ff0000a4800' or msg.origin != 0 or msg.token != self.p['tokens'][self.p['namespace'] + '/motor_3/motor_controller']:
            self.c_brake_first = self.c_brake_last = 0
            return
        if not self.c_brake_last or ns - self.c_brake_last >= 4000000:
            self.c_brake_first = ns
        self.c_brake_last = ns

    def bus_status(self, msg):
        expected = self.p['tokens']
        if msg.epoch != self.epoch or dict(zip(msg.client_names, msg.client_tokens)) != expected or msg.observer_dropped:
            raise ValueError('Broker binding changed or observer dropped data')
        if msg.backend != ('serial' if self.p['domain'] == 0 else 'sim'):
            raise ValueError('Wrong bus backend')
        self.status, self.bus_at = msg, time.monotonic_ns()
        self.record('bus', ready=msg.ready, error=msg.error, epoch=msg.epoch, dropped=msg.observer_dropped)

    def b_state(self, msg):
        if self.status is not None and not self.status.ready:
            # Revoked driver sessions lose their metadata at terminal latch.
            # Do not turn that stale metadata into a new STOP or a valid pose.
            # Final disable is established separately from raw CAN and FD times.
            self.bstate, self.b_at = None, time.monotonic_ns()
            self.record('B_unavailable_after_latch', status=msg.status,
                        absolute_valid=msg.absolute_position_valid, mode=msg.mode,
                        simulated=msg.simulated, ready=msg.ready)
            return
        if (msg.status != 0 or not msg.absolute_position_valid or msg.simulated != (self.p['domain'] == 209)
                or msg.mode != 1 or msg.task_active or msg.target_active or msg.control_owner):
            raise ValueError('B state is not independently disabled and calibrated')
        if min(msg.position - B_FACES[0], B_FACES[1] - msg.position) < .15:
            raise ValueError('B driver absolute face reserve lost')
        self.bstate, self.b_at = msg, time.monotonic_ns()
        self.record('B', position=msg.position, received=msg.feedback_receive_time,
                    fresh=msg.feedback_fresh, ready=msg.ready)

    def array(self, msg, length):
        d = list(msg.data)
        if msg.layout.dim or msg.layout.data_offset or len(d) != length or d[0] != 1 or d[1] != self.epoch:
            raise ValueError('Invalid broker status envelope')
        if not 0 < d[2] <= time.monotonic_ns():
            raise ValueError('Invalid broker status timestamp')
        return d

    def recovery_status(self, msg):
        self.recovery = self.array(msg, 9)
        self.record('recovery', data=self.recovery)
        if self.recovery[3] >= 2:
            self.holds.clear()
        if self.recovery[3] in (7, 8) and not self.terminal_at:
            self.terminal_at = time.monotonic_ns()

    def supervision_status(self, msg):
        self.supervision = self.array(msg, 12)

    def monitor_status(self, msg):
        d = list(msg.data)
        if len(d) != 4 or msg.layout.dim or msg.layout.data_offset or d[0] != self.epoch or d[2] > time.monotonic_ns():
            raise ValueError('Invalid independent monitor heartbeat')
        self.monitor = d

    def fresh(self, now):
        phase = self.recovery[3] if self.recovery else 0
        limit = 4000000 if phase == 1 else 20000000
        return (not self.error and len(self.latest) == 3
                and all(0 <= now - v['ns'] < (20000000 if i == 2 else limit) for i, v in self.latest.items())
                and self.bstate is not None and self.bstate.feedback_fresh
                and 0 <= now - int(self.bstate.feedback_receive_time * 1e9) < 20000000
                and now - self.b_at < 20000000 and self.status is not None and now - self.bus_at < 100000000)

    def stop(self, reason):
        first = not self.error
        if first:
            self.error = reason
        self.holds.clear()
        now = time.monotonic_ns()
        if not self.stop_at:
            self.stop_at = now
        requested = False
        if self.stop_client.service_is_ready() and now - self.stop_sent >= 50000000:
            self.stop_sent = now
            self.stop_future = self.stop_client.call_async(Trigger.Request())
            requested = True
        # STOP and heartbeat withdrawal must not depend on a working recorder.
        try:
            if first:
                self.record('failure', reason=reason)
            if requested:
                self.record('emergency_stop_requested', reason=reason)
        except (OSError, RuntimeError):
            pass

    def operation(self, axis, operation):
        self.req += 1
        msg = MotorRequest(client_id='finite_neutral_owner', request_id=self.req,
                           kind=2, operation=operation, valid_for=.5)
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.control[axis].publish(msg)
        self.record('operation', axis=axis, operation=operation, sequence=self.req)

    def recovery_request(self, op):
        self.rseq += 1
        self.recovery_pub.publish(UInt64MultiArray(data=[self.epoch, self.rseq, time.monotonic_ns(), op]))
        self.record('recovery_request', operation=op, sequence=self.rseq)
        self.last_request = time.monotonic_ns()

    def setpoints(self, now):
        if now - self.last_target < 8000000:
            return
        self.last_target = now
        for i in sorted(self.holds):
            kd, ff = (819, 2050) if i == 1 else (164, 2048)
            self.target_seq[i] += 1
            target = MotorTarget(mode=1, position=0., velocity=0., kp=0., kd=(kd + .5) * 5 / 4095,
                                 torque=(ff if i == 1 else ff + .5) * 20 / 4095 - 10,
                                 velocity_limit=0., current_ratio=0.)
            msg = MotorSetpoint(client_id='finite_neutral_owner', sequence=self.target_seq[i],
                                valid_for=.03, target=target, hold_until_lease_expiry=False)
            msg.header.stamp = self.node.get_clock().now().to_msg()
            self.targets[i].publish(msg)
            self.record('setpoint', axis=i, kd=kd, ff=ff, sequence=self.target_seq[i])

    def change(self, stage, now):
        self.stage, self.stage_at = stage, now
        self.record('stage', stage=stage)

    def owner(self, now):
        phase = self.recovery[3] if self.recovery else 0
        if phase >= 2 or (self.status is not None and not self.status.ready):
            self.holds.clear()
            return
        if self.stage == 'waiting':
            if (self.fresh(now) and self.status.ready and self.monitor and self.monitor[3]
                    and now - self.monitor[2] < 20000000 and self.supervision and self.supervision[5]
                    and all(v['status'] == 0 for v in self.latest.values())):
                self.operation(1, 1)
                self.change('enable_A', now)
        elif self.stage == 'enable_A':
            if self.latest[1]['status'] == 1:
                self.holds.add(1)
                self.change('hold_A', now)
        elif self.stage == 'hold_A' and now - self.stage_at >= 20000000:
            self.operation(3, 1)
            self.change('enable_C', now)
        elif self.stage == 'enable_C' and self.latest[3]['status'] == 1:
            self.holds.add(3)
            self.warm_deadline = now + 20000000
            self.change('warm', now)
        elif self.stage in ('warm', 'arm'):
            if now >= self.warm_deadline:
                self.stop('20ms initial native/arm deadline expired')
                return
            if phase == 1:
                self.arm_at = self.recovery[2]
                self.armed_once = True
                self.change('brake', now)
            elif self.stage == 'warm':
                good = all(len(self.history[i]) >= 4 and self.latest[i]['status'] == 1
                           and self.history[i][-1]['ns'] - self.history[i][0]['ns'] >= 6000000
                           and now - self.latest[i]['ns'] < 2000000 for i in (1, 3))
                if good:
                    self.recovery_request(0)
                    self.change('arm', now)
            elif now - self.last_request >= 2000000:
                self.recovery_request(0)
        elif self.stage == 'brake':
            if (self.c_brake_first and self.c_brake_last - self.c_brake_first >= 300000000
                    and now - self.c_brake_last < 4000000):
                self.recovery_request(2)
                self.normal_requested = True
                self.change('finish', now)
            elif now - self.stage_at >= 1000000000:
                self.recovery_request(1)
                self.change('fault_handoff', now)
        elif self.stage == 'finish':
            if now - self.stage_at >= 20000000:
                self.recovery_request(1)
                self.change('fault_handoff', now)
            elif now - self.last_request >= 2000000:
                self.recovery_request(2)
        elif self.stage == 'fault_handoff':
            if now - self.stage_at >= 20000000:
                self.stop('Finite recovery request not acknowledged')
            elif now - self.last_request >= 2000000:
                self.recovery_request(1)
        if self.stage in ('waiting', 'enable_A', 'hold_A', 'enable_C') and now - self.go['at'] > 2000000000:
            self.stop('Finite enable/setup deadline expired')
        if not self.error:
            self.setpoints(now)

    def disabled(self):
        if len(self.latest) != 3 or not self.recovery or self.recovery[3] not in (7, 8):
            return False
        if self.recovery[3] == 7:
            return all(v['status'] == 0 and v['ns'] > self.recovery[7] for v in self.latest.values())
        return len(self.off_after) == 3 and all(
            v['status'] == 0 and v['ns'] > self.off_after[i] for i, v in self.latest.items())

    def pump(self):
        rclpy.spin_once(self.node, timeout_sec=.0002)
        for sub, callback in ((self.raw_sub, self.raw), (self.tx_sub, self.tx)):
            for _ in range(128):
                with sub.handle:
                    item = sub.handle.take_message(sub.msg_type, sub.raw)
                if item is None:
                    break
                callback(item[0])
            else:
                raise RuntimeError('Observer queue drain bound exceeded')

    def activity_expired(self, now):
        return now - self.go['at'] >= 15000000000

    def run(self):
        signal.signal(signal.SIGTERM, lambda *_: setattr(self, 'requested_signal', True))
        signal.signal(signal.SIGINT, lambda *_: setattr(self, 'requested_signal', True))
        (self.output / (self.role + '-READY.json')).write_text(json.dumps(dict(pid=os.getpid(), at=time.monotonic_ns())))
        gc.disable()
        try:
            while time.monotonic_ns() < self.p['deadline_ns']:
                try:
                    self.pump()
                    now = time.monotonic_ns()
                    if now >= self.p['deadline_ns'] - 1000000000:
                        self.stop('Absolute lifetime shutdown reserve')
                    if not self.go and Path(self.p['go']).exists():
                        self.go = json.loads(Path(self.p['go']).read_text())
                        if self.go['epoch'] != self.epoch or not 0 <= now - self.go['at'] < 1000000000:
                            raise ValueError('Invalid one-shot start gate')
                        self.record('go', gate=self.go)
                    if self.requested_signal:
                        self.stop('Worker interrupted')
                    if self.go:
                        if self.activity_expired(now):
                            self.stop('15s active worker deadline')
                        if now - self.last_hb >= 5000000:
                            self.last_hb = now
                            ready = self.fresh(now)
                            if ready:
                                self.seq += 1
                                self.hb.publish(UInt64MultiArray(data=[self.epoch, self.seq, now]))
                            if self.role == 'monitor':
                                self.ready_pub.publish(UInt64MultiArray(data=[self.epoch, self.seq, now, int(ready)]))
                        if self.role == 'owner' and not self.error:
                            self.owner(now)
                    if self.error:
                        self.stop(self.error)
                    if self.terminal_at and self.disabled():
                        if now - self.terminal_at >= 30000000:
                            break
                    if self.stop_at and now - self.stop_at >= 1000000000:
                        raise RuntimeError('Emergency STOP/native confirmation deadline')
                except Exception as error:
                    self.stop(repr(error))
                    if self.stop_at and time.monotonic_ns() - self.stop_at >= 1000000000:
                        break
            else:
                self.stop('Absolute finite worker lifetime expired')
            result = dict(role=self.role, epoch=self.epoch, error=self.error, stage=self.stage,
                          broker_phase=self.recovery, disabled_confirmed=self.disabled(),
                          armed=self.armed_once, normal_requested=self.normal_requested,
                          stop_at=self.stop_at, last_native=self.latest, records=self.count,
                          broker_reason=self.status.error if self.status else None,
                          finished=time.monotonic_ns(), goal_complete=False)
            self.record('result', result=result)
            self.logfile.flush()
            (self.output / (self.role + '-RESULT.json')).write_text(json.dumps(result, indent=2))
            return result
        finally:
            gc.enable()
            self.logfile.close()
            self.node.destroy_node()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--plan', required=True)
    parser.add_argument('--role', choices=('owner', 'monitor'), required=True)
    args = parser.parse_args()
    plan = json.loads(Path(args.plan).read_text())
    if plan['source']['sha256'] != hashlib.sha256(Path(__file__).read_bytes()).hexdigest():
        raise ValueError('Worker source pin changed')
    environment = read_ref(plan['environment'])
    if dict(os.environ) != environment or os.environ['ROS_DOMAIN_ID'] != str(plan['domain']):
        raise ValueError('Worker environment differs from plan')
    if plan['domain'] == 0:
        if plan['bus'] != '/can/main' or plan['namespace'] != '':
            raise ValueError('Wrong real pilot endpoint')
        binding = read_ref(plan['binding'])
        if binding['epoch'] != plan['epoch'] or binding['tokens'] != plan['tokens']:
            raise ValueError('Real binding changed')
        if read_ref(binding['manifest']) != read_ref(plan['manifest']):
            raise ValueError('Real manifest changed')
    elif plan['domain'] != 209 or not re.fullmatch(r'/dwell_relative_private418_\d+_\d+_\d+/can', plan['bus']):
        raise ValueError('Wrong private pilot endpoint')
    if not 0 < plan['deadline_ns'] - time.monotonic_ns() <= 30000000000:
        raise ValueError('Invalid finite worker lifetime')
    rclpy.init()
    try:
        result = Worker(plan, args.role).run()
    finally:
        rclpy.shutdown()
    raise SystemExit(0 if result['disabled_confirmed'] and not result['error'] else 1)


if __name__ == '__main__':
    main()
