"""Passive A/C diagnostic proofs, instantiated separately by parent and monitor.

This module has no ROS, process, or motor I/O. It requires the copied, pinned
C26/OffProof modules beside it. FD submission is never evidence of disabled
hardware. All clocks are delivered host clocks, not device application time.
"""
from collections import deque
import copy
import math
from c26_contract import C26Proof
from c26_base import raw_tuple, ZERO
from trial_contract import OffProof, idle_witness
from broker_identity import clients_match
from ac_independent_exchange import Capabilities, exchange, source_clock

AXES = (1, 2, 3)
A_TARGET = dict(mode=1, position=0., velocity=0., kp=0.,
                kd=819.5*5/4095, torque=2050.5*20/4095-10)
A_CODES = (32767, 2047, 0, 819, 2050)
FD = 'fffffffffffffffd'
FC = 'fffffffffffffffc'
REJECT_DISABLED = 'target requires confirmed enabled motor and matching mode'
SUPERSEDED = 'Superseded by a newer target before the control cycle.'


def require(ok, message):
    if not ok:
        raise ValueError(message)


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def fresh(stamp, now, limit=.020):
    return finite(stamp) and finite(now) and 0 <= now-stamp < limit


def disabled(state):
    return (state['phase'] == state['status'] == 0 and not state['target_active']
            and not state['active_source'] and not state['control_owner'] and not state['task_active'])


class AProof:
    """Fixed A native damping, including independently fenced late rejections."""
    def __init__(self, source, started):
        require(isinstance(source, str) and source, 'A source required')
        self.source, self.created = source, started
        self.enable = self.arm = self.start = self.fd_fence = self.fd_wire = None
        self.off_notice = self.fc = self.first_ack = self.prepared = None
        self.first_hold = None
        self.discovery = self.state_row = self.wire_row = None
        self.state_at = None
        self.targets, self.replies, self.controls, self.control_replies = {}, {}, {}, {}
        self.last_sequence = 0
        self.late_rejections = []
        self.failure = None

    def target(self, row, now):
        sequence = row['sequence']
        require(row['client_id'] == self.source and type(sequence) is int
                and sequence == self.last_sequence+1 and row['request_id'] == sequence
                and row['valid_for'] == .05 and row['token'] == ''
                and row['hold_until_lease_expiry'] is False
                and all(row['target'][k] == v for k, v in A_TARGET.items()), 'Invalid A target/sequence')
        require(sequence <= 2 and self.enable is None or sequence > 2 and self.arm is not None,
                'A target outside discovery/ARM')
        age = row['source_now_ns'] - row['source_stamp_ns']
        require(type(age) is int and 0 <= age < 20_000_000, 'A target source clock stale/future')
        published = now-age*1e-9
        require(self.last_sequence == 0 or row['source_stamp_ns'] >
                self.targets[self.last_sequence]['row']['source_stamp_ns'], 'A target stamp did not advance')
        require(self.off_notice is None or published <= self.off_notice,
                'A publication after bound OFF notice')
        self.targets[sequence] = dict(row=copy.deepcopy(row), observed=now, published=published)
        self.last_sequence = sequence
        self._resolve_late(now)

    def reply(self, row, now):
        require(row['client_id'] == self.source and row['request_id'] == row['target_sequence'],
                'A target reply identity')
        sequence = row['target_sequence']
        require(sequence not in self.replies, 'Duplicate A target reply')
        self.replies[sequence] = dict(row=copy.deepcopy(row), observed=now)
        if sequence <= 2:
            return
        if row['success']:
            if self.first_ack is None:
                self.first_ack = dict(row=copy.deepcopy(row), observed=now)
        elif row['message'] == SUPERSEDED:
            pass
        elif row['message'] == REJECT_DISABLED:
            require(self.fd_fence is not None and now >= self.fd_fence,
                    'A rejected before normal FD fence')
            self.late_rejections.append(dict(sequence=sequence, observed=now, proved=None))
            self._resolve_late(now)
        else:
            raise ValueError('Unexpected A target rejection: '+row['message'])

    def _resolve_late(self, now):
        for entry in self.late_rejections:
            if entry['proved'] is not None:
                continue
            target = self.targets.get(entry['sequence'])
            reply = self.replies[entry['sequence']]['row']
            if target is not None and self.fd_wire is not None:
                require(target['observed'] <= entry['observed']+.020
                        and target['published'] >= self.fd_fence-.050
                        and reply['source_stamp_ns'] >= target['row']['source_stamp_ns']
                        and self.fd_fence <= self.fd_wire <= entry['observed'],
                        'A late rejection lacks target/FD/source chronology')
                entry['proved'] = dict(target=copy.deepcopy(target), fd_wire=self.fd_wire, at=now)
            require(entry['proved'] is not None or now-entry['observed'] <= .020,
                    'A late rejection evidence deadline')

    def probe(self, metadata, sequence):
        if sequence not in self.targets or sequence not in self.replies or self.state_row is None:
            return False
        target, reply = self.targets[sequence]['row'], self.replies[sequence]['row']
        detail = metadata['axes']['1']
        allowed = [REJECT_DISABLED]
        if sequence == 1:
            allowed += ['stale, replayed or future target timestamp/sequence/validity']
        require(metadata['type'] == ('PROBED' if sequence == 1 else 'CHECKED')
                and metadata['client_id'] == self.source and metadata['valid_for'] == .05
                and set(metadata['axes']) == {'1'}
                and detail['last_sequence'] == detail['request_id'] == detail['probe_count'] == sequence
                and detail['stamp_sec'] == target['header']['stamp']['sec']
                and detail['stamp_nanosec'] == target['header']['stamp']['nanosec']
                and reply['success'] is False and reply['message'] in allowed and disabled(self.state_row),
                'A disabled discovery mismatch')
        if sequence == 2:
            require(1 in self.targets and target['source_stamp_ns'] > self.targets[1]['row']['source_stamp_ns'],
                    'A CHECK timestamp did not advance')
        return True

    def state(self, row, now):
        if self.enable is None:
            require(disabled(row), 'A activity before ENABLE fence')
        self.state_row, self.state_at = copy.deepcopy(row), now

    def wire(self, frame, now):
        if frame['can_id'] != 1:
            return
        stamp = frame['received_steady']*1e-9
        if stamp < self.created:
            return
        require(fresh(stamp, now) and frame['length'] == 8
                and not any(frame[k] for k in ('fd', 'error', 'extended', 'rtr')), 'Invalid A raw TX')
        raw = bytes(frame['data'][:8]).hex()
        require(self.enable is not None and stamp >= self.enable, 'A raw output before ENABLE')
        if raw == FC:
            require(self.fc is None and self.fd_fence is None, 'Repeated/late A FC')
            self.fc = stamp
        elif raw == FD:
            require(self.fd_fence is not None and stamp >= self.fd_fence and self.fd_wire is None,
                    'Unfenced/repeated A FD')
            self.fd_wire = stamp
            self._resolve_late(now)
        else:
            require(self.fd_wire is None, 'A MIT after actual FD')
            codes, decoded = raw_tuple(raw)
            startup_zero = (raw == ZERO and self.first_hold is None and self.start is None
                            and stamp <= self.enable+.050)
            require(codes == A_CODES or startup_zero,
                    'A raw tuple changed or premature NEUTRAL')
            if codes == A_CODES:
                require(self.fc is not None and self.arm is not None and stamp >= self.arm,
                        'A damping tuple before FC/ARM')
                if self.first_hold is None:
                    self.first_hold = stamp
            self.wire_row = dict(time=stamp, codes=codes, decoded=decoded)

    def preparation(self, now):
        if self.prepared is not None:
            return self.prepared
        s, w = self.state_row, self.wire_row
        if not (self.arm is not None and self.fc is not None and self.first_ack is not None
                and s and w and self.enable <= self.fc <= self.arm < w['time'] <= now
                and fresh(w['time'], now) and w['codes'] == A_CODES
                and s['phase'] == 2 and s['status'] == 1 and s['target_active']
                and s['active_source'] == self.source and not s['output_inhibited']
                and fresh(s['feedback_receive_time'], now) and fresh(self.state_at, now, .1)
                and s['applied_target_sequence'] >= self.first_ack['row']['target_sequence']
                and s['accepted_target_sequence'] >= s['applied_target_sequence']
                and abs(s['velocity']) <= .1
                and all(s['active_target'][k] == v for k, v in A_TARGET.items())):
            return None
        require(now-self.enable <= .05 and now-self.arm <= .05, 'A preparation50ms expired')
        self.prepared = dict(at=now, state=copy.deepcopy(s), wire=copy.deepcopy(w),
                             first_ack=copy.deepcopy(self.first_ack), fc=self.fc)
        return self.prepared

    def phase(self, kind, sent, metadata=None):
        require(finite(sent) and sent >= self.created, 'Invalid A phase clock')
        if kind == 'A_DISCOVERY':
            require(self.discovery is None and self.probe(metadata['probe'], 1)
                    and self.probe(metadata['check'], 2), 'A discovery not proved')
            self.discovery = copy.deepcopy(metadata)
        elif kind == 'A_ENABLE':
            require(self.discovery is not None and self.enable is None, 'A ENABLE before discovery/repeated')
            self.enable = sent
        elif kind == 'A_ARM':
            require(self.enable is not None and self.arm is None and 0 <= sent-self.enable <= .05,
                    'A ARM outside ENABLE50ms')
            self.arm = sent
        elif kind == 'A_START':
            require(self.prepared is not None and self.start is None
                    and all(finite(metadata[k]) for k in ('armed', 'started', 'observed'))
                    and self.arm <= metadata['armed'] <= sent <= metadata['started'] <= metadata['observed']
                    and metadata['observed']-self.arm <= .05, 'A START without preparation/fixed50ms')
            self.start = metadata['started']
        elif kind == 'A_FD':
            require(self.start is not None and self.fd_fence is None, 'Invalid A FD fence')
            self.fd_fence = sent  # Composite proves C-off + 5 s independently first.
        elif kind == 'A_OFF':
            require(self.fd_wire is not None and self.off_notice is None, 'A OFF before actual FD/repeated')
            received = metadata['producer_received']
            require(finite(received) and received >= sent and self.start+31.0 <= received <= self.start+31.5,
                    'A producer OFF receipt clock outside finite plan')
            require(all(t['published'] <= received for t in self.targets.values()),
                    'A target publication after producer received OFF')
            self.off_notice = received  # Composite also requires same-acquisition actual off.
        else:
            raise ValueError('Unknown A milestone')

    def control(self, row, now):
        require(row['client_id'] == self.source and row['kind'] == 2, 'Unexpected A control source/kind')
        operation = row['operation']
        fence = self.enable if operation == 1 else self.fd_fence if operation == 2 else None
        require(fence is not None and now >= fence and row['request_id'] not in self.controls,
                'A operation outside ENABLE/FD fence; NEUTRAL is abnormal')
        require(source_clock(row, now) >= fence, 'A operation published before its fence')
        self.controls[row['request_id']] = dict(row=copy.deepcopy(row), observed=now, fence=fence)
        self._check_operations(now)

    def control_reply(self, row, now):
        require(row['client_id'] == self.source and row['kind'] == 2 and row['success'] is True
                and row['request_id'] not in self.control_replies, 'A operation reply failed/repeated')
        require(self.enable is not None, 'A operation reply before ENABLE fence')
        source_clock(row, now)
        self.control_replies[row['request_id']] = dict(row=copy.deepcopy(row), observed=now)
        self._check_operations(now)

    def _check_operations(self, now):
        for request_id, reply in self.control_replies.items():
            request = self.controls.get(request_id)
            if request is not None:
                exchange(request, reply, request['fence'], request['fence']+.050)
            else:
                require(now <= reply['observed']+.020, 'A operation reply lacks matching request')

    def operation_proved(self, operation):
        entries = [v for v in self.controls.values() if v['row']['operation'] == operation]
        if len(entries) != 1:
            return False
        e = entries[0]; reply = self.control_replies.get(e['row']['request_id'])
        return exchange(e, reply, e['fence'], e['fence']+.050)

    def tick(self, now):
        if self.enable is not None and self.prepared is None:
            require(now <= self.enable+.05, 'A ENABLE preparation50ms expired')
        if self.arm is not None and self.start is None:
            require(now <= self.arm+.05, 'A ARM START50ms expired')
        if self.fd_fence is not None and now > self.fd_fence+.05:
            require(self.operation_proved(2), 'A FD reply50ms expired')
        self._resolve_late(now)
        self._check_operations(now)

    def report(self):
        return dict(source=self.source, enable=self.enable, arm=self.arm, start=self.start,
                    fd_fence=self.fd_fence, fd_wire=self.fd_wire, off_notice=self.off_notice,
                    prepared=copy.deepcopy(self.prepared), discovery=copy.deepcopy(self.discovery),
                    first_hold=self.first_hold,
                    target_count=self.last_sequence, reply_count=len(self.replies),
                    controls=copy.deepcopy(self.controls), control_replies=copy.deepcopy(self.control_replies),
                    late_rejections=copy.deepcopy(self.late_rejections))


class ACProof:
    """Independent physical guards and separate A/C stopping lifecycles."""
    def __init__(self, config, now):
        self.c, self.created = copy.deepcopy(config), now
        self.identities = {int(k): v for k, v in config['identities'].items()}
        require(set(self.identities) == set(AXES), 'ABC identities required')
        self.sources = {1: config['a_source'], 3: config['c_source']}
        require(self.sources[1] != self.sources[3], 'Separate A/C sources required')
        self.capabilities = Capabilities({**self.sources, 2: config['stop_sources'][0]})
        self.a = AProof(self.sources[1], now)
        self.c26 = C26Proof(self.sources[1], self.sources[3], self.identities,
                           config['bus_identity']['epoch'], now, config['native_entry'], release_face='unloaded')
        self.off = OffProof(self.identities, now)
        self.states, self.state_times, self.samples, self.sample_times = {}, {}, {}, {}
        self.wire = {a: deque(maxlen=4096) for a in AXES}
        self.first_fd, self.previous = {}, {}
        self.last_tx = {}
        self.initial_raw_discarded = {a: dict(count=0, first=None, last=None) for a in AXES}
        self.startup_feedback_discarded = {a: dict(count=0, first=None, last=None) for a in AXES}
        self.bus = self.legacy = None
        self.bus_at = self.legacy_at = None
        self.armed = self.failure = self.emergency = self.finished = None
        self.peaks = {a: dict(speed=0., travel=0., torque=0., native=0.) for a in AXES}
        self.checked = {a: 0 for a in AXES}
        self.native_checked = {a: 0 for a in AXES}
        self.events = []
        self.failure_evidence = None
        self.emergency_feedback_gaps = []
        self.legacy_capability_traffic = dict(requests={a:0 for a in AXES},replies={a:0 for a in AXES})

    def fail(self, reason, now):
        if self.failure is None:
            self.failure = str(reason)
            self.events.append(dict(type='FAILURE', time=now, reason=self.failure))
        return False

    def dispatch(self, method, *args):
        now = args[-1]
        try:
            getattr(self, method)(*args)
        except (ValueError, KeyError, TypeError, RuntimeError, OverflowError) as error:
            if self.failure_evidence is None:
                self.failure_evidence = dict(method=method, observed=now, arguments=copy.deepcopy(args[:-1]),
                                            freshness=self.freshness_snapshot(now))
            self.fail(f'{method}: {error}', now)

    def state(self, axis, row, now):
        require(all(row[k] == v for k, v in self.identities[axis].items()), 'Motor identity changed')
        require(row['ready'] and not row['host_fault'] and not row['device_fault']
                and not row['control_owner'] and not row['task_active'], 'Motor owner/fault/task changed')
        require(row['active_source'] in ('', self.sources.get(axis, '')), 'Motor source changed')
        require(all(finite(row[k]) for k in ('feedback_receive_time', 'mos_temperature', 'rotor_temperature'))
                and max(row['mos_temperature'], row['rotor_temperature']) < (48 if axis == 3 else 50),
                'Invalid/hot motor state')
        require(axis != 2 or disabled(row), 'B must remain disabled')
        require(self.armed is not None or disabled(row), 'Activity before both observers armed')
        self.states[axis], self.state_times[axis] = copy.deepcopy(row), now
        if self.emergency is None:
            self.c26.state(axis, row, now)
            if axis == 1:
                self.a.state(row, now)
            start = self.a.start if axis == 1 else self.c26.plan_started if axis == 3 else None
            fence = self.a.fd_fence if axis == 1 else self.c26.plan_end if axis == 3 else None
            if start is not None and now >= start and (fence is None or now < fence):
                require(row['phase'] == 2 and row['status'] == 1 and row['target_active']
                        and row['active_source'] == self.sources[axis] and not row['output_inhibited'],
                        'Active source/state lost before planned withdrawal')
        if self.off.matched_at(axis, row['feedback_receive_time']):
            require(disabled(row), 'State reenabled after matched off')

    def feedback(self, axis, row, now):
        require(row['motor_id'] == axis and row['absolute_position_valid']
                and type(row['feedback_count']) is int and row['feedback_count'] >= 0
                and all(finite(row[k]) for k in ('receive_time', 'position', 'native_position', 'absolute_position',
                                                  'velocity', 'torque', 'mos_temperature', 'rotor_temperature')),
                'Invalid compact feedback')
        # Discovery can alternate fresh and queued old samples while DDS/raw
        # readers initialize. An expired, inactive pre-ARM sample is never guard
        # evidence, even if a fresh sample was seen earlier. ARM still requires
        # current fresh data; emergency/off-tail and armed paths never skip it.
        if (self.armed is None and self.emergency is None and not row['target_active']
                and 0 <= row['receive_time'] < now-.020
                and (axis not in self.samples or
                     row['receive_time'] > self.samples[axis]['receive_time'] and
                     row['feedback_count'] > self.samples[axis]['feedback_count'])):
            entry=self.startup_feedback_discarded[axis]
            sample=dict(acquired=row['receive_time'],observed=now,feedback_count=row['feedback_count'])
            entry['count']+=1
            entry['first']=sample if entry['first'] is None else entry['first']
            entry['last']=sample
            return
        require(fresh(row['receive_time'], now), 'Own-axis feedback20ms expired')
        require(max(row['mos_temperature'], row['rotor_temperature']) < (48 if axis == 3 else 50), 'Hot feedback')
        if self.armed is not None:
            old = self.previous.get(axis)
            if old is not None:
                require(row['feedback_count'] > old[0] and row['receive_time'] > old[1],
                        'Feedback count/time replay')
                if row['feedback_count'] != old[0]+1:
                    require(self.emergency is not None, 'Feedback count gap')
                    # Preserve the failed run, but let a recovered fresh stream
                    # provide independent stop evidence. Gaps during an already
                    # started fixed tail invalidate that tail permanently.
                    self.emergency_feedback_gaps.append(dict(axis=axis, before=list(old),
                        after=[row['feedback_count'],row['receive_time']], observed=now,
                        during_tail=self.off.tail_started is not None))
                    if self.off.tail_started is not None:
                        self.off.failure = self.off.failure or 'Typed feedback gap during disabled tail'
            self.previous[axis] = (row['feedback_count'], row['receive_time'])
        self.samples[axis], self.sample_times[axis] = copy.deepcopy(row), now
        self.off.feedback(axis, row)
        if self.armed is None:
            return
        values = dict(speed=abs(row['velocity']), travel=abs(row['position']-self.c['origins'][str(axis)]),
                      torque=abs(row['torque']))
        for k, limit in [('speed', .5), ('travel', .20), ('torque', .8)]:
            self.peaks[axis][k] = max(self.peaks[axis][k], values[k])
            require(values[k] <= limit, f'Axis{axis} {k} boundary')
        self.checked[axis] += 1
        require(axis != 2 or not row['target_active'], 'B active target in feedback')
        prior = next((v for v in reversed(self.wire[axis]) if v['time'] <= row['receive_time']), None)
        matched = self.off.matched_at(axis, row['receive_time'])
        if prior is not None and not matched:
            d = prior['decoded']; ident = self.identities[axis]
            value = d[2]*(d[0]-row['native_position']) + d[3]*(d[1]-ident['direction']*row['velocity'])+d[4]
            self.peaks[axis]['native'] = max(self.peaks[axis]['native'], abs(value))
            self.native_checked[axis] += 1
            require(finite(value) and abs(value) <= .8, 'Complete P+D+FF boundary')
        start = self.a.start if axis == 1 else self.c26.plan_started if axis == 3 else None
        if self.emergency is None and start is not None and row['receive_time'] >= start and not matched:
            require(prior is not None and fresh(prior['time'], row['receive_time']),
                    'Missing/future/stale native tuple while output may be active')
        # Host target_active is not acquisition status. Raw matching proves off;
        # active source continuity is checked on State and the source/raw paths.

    def tx(self, frame, now):
        stamp, axis = frame['received_steady']*1e-9, frame['can_id']
        if stamp < self.created or axis not in AXES:
            return
        require(fresh(stamp, now) and frame['length'] == 8
                and not any(frame[k] for k in ('fd', 'error', 'extended', 'rtr')), 'Invalid/future selected TX')
        require(axis not in self.last_tx or stamp > self.last_tx[axis], 'Selected TX replay/regression')
        self.last_tx[axis] = stamp
        raw = bytes(frame['data'][:8]).hex()
        require(axis != 2 or raw == FD, 'B MIT/ENABLE/other output forbidden')
        self.off.wire(frame)
        if raw == FD:
            self.first_fd.setdefault(axis, stamp)
        elif raw == FC:
            require(axis not in self.first_fd, 'Reenable after FD')
        else:
            require(axis not in self.first_fd, 'MIT after actual FD')
            codes, decoded = raw_tuple(raw)
            self.wire[axis].append(dict(time=stamp, codes=codes, decoded=decoded))
        if self.emergency is None:
            self.a.wire(frame, now)
            self.c26.wire(frame, now)

    def rx(self, frame, now):
        if frame['can_id'] in {v['master_id'] for v in self.identities.values()}:
            stamp = frame['received_steady']*1e-9
            data = list(frame['data'][:8])
            axis = data[0] & 15 if data else None
            initial_disabled = (self.armed is None and self.emergency is None and axis in AXES
                and frame['can_id'] == self.identities[axis]['master_id']
                and frame['length'] == len(data) == 8
                and not any(frame[k] for k in ('fd', 'error', 'extended', 'rtr'))
                and data[0] >> 4 == 0 and not (data[1] == 0 and data[2] in (0x33, 0x55, 0xaa))
                and finite(stamp) and 0 <= stamp < now-.020
                and (axis not in self.off.raw_latest or stamp > self.off.raw_latest[axis][0]))
            if initial_disabled:
                entry = self.initial_raw_discarded[axis]
                sample = dict(acquired=stamp, observed=now, data_hex=bytes(data).hex())
                entry['count'] += 1
                entry['first'] = sample if entry['first'] is None else entry['first']
                entry['last'] = sample
                return  # Cannot qualify READY, ARM, a torque guard, or an off tail.
            require(fresh(stamp, now), 'Raw compact delivery20ms expired')
        self.off.compact_rx(frame)

    def target(self, axis, row, now):
        require(axis in self.sources and row['client_id'] == self.sources[axis], 'Unexpected target axis/source')
        if self.emergency is None:
            if axis == 1:
                self.a.target(row, now)
            else:
                self.c26.target(axis, row, now)

    def control(self, axis, row, now):
        if row['kind']==4 and row['client_id']==self.c['legacy_witness']['controller_source']:
            self.legacy_capability_traffic['requests'][axis]+=1
            return  # CAPABILITIES cannot enable, change mode, or write a register.
        if row['kind'] == 4 and self.armed is None:
            self.capabilities.request(axis, row, now)
            return
        require(row['kind'] == 2, 'Unexpected control kind')
        if row['operation'] == 2 and row['client_id'] in self.c['stop_sources']:
            require(self.emergency is not None or axis == 2 and self.a.fd_fence is not None,
                    'Supervisor DISABLE outside final/abort fence')
            return
        require(axis in self.sources and row['client_id'] == self.sources[axis], 'Unexpected operation source/axis')
        if self.emergency is None:
            if axis == 1:
                self.a.control(row, now)
            else:
                self.c26.control_request(axis, row, now)

    def reply(self, axis, row, now):
        if row['kind']==4 and row['client_id']==self.c['legacy_witness']['controller_source']:
            self.legacy_capability_traffic['replies'][axis]+=1
            return  # Does not qualify the separately joined own-source capability proof.
        if self.emergency is not None:
            return
        if row['kind'] == 4 and self.armed is None:
            self.capabilities.reply(axis, row, now)
            return
        if row['client_id'] in self.c['stop_sources']:
            return
        require(axis in self.sources and row['client_id'] == self.sources[axis], 'Unexpected reply source')
        if axis == 1:
            (self.a.reply if row['kind'] == 11 else self.a.control_reply)(row, now)
        elif row['kind'] == 11:
            self.c26.target_reply(axis, row, now)
        else:
            self.c26.control_reply(axis, row, now)

    def native(self, axis, row, now):
        if self.emergency is None:
            self.c26.native(axis, row, now)

    def bus_status(self, row, now):
        b = self.c['bus_identity']
        require(row['epoch'] == b['epoch'] and row['ready'] and row['endpoint_ready']
                and not row['maintenance_owner'] and not row['group_faults'] and not any(row['client_faults'])
                and clients_match(row, b['clients']) and row['observer_dropped'] == b['observer_dropped'],
                'Broker identity/fault/maintenance/drop changed')
        self.bus, self.bus_at = copy.deepcopy(row), now

    def legacy_state(self, row, now):
        require(idle_witness(row) == self.c['legacy_witness'], 'Legacy IDLE witness changed')
        self.legacy, self.legacy_at = copy.deepcopy(row), now

    def fresh_all(self, now):
        return (self.bus is not None and fresh(self.bus_at, now, .2)
                and self.legacy is not None and fresh(self.legacy_at, now, .2)
                and all(a in self.off.raw_latest and fresh(self.off.raw_latest[a][0], now) for a in AXES)
                and all(a in self.states and a in self.samples and self.states[a]['feedback_fresh']
                        and self.states[a]['absolute_position_valid'] and fresh(self.state_times[a], now, .1)
                        and fresh(self.states[a]['feedback_receive_time'], now)
                        and fresh(self.samples[a]['receive_time'], now) for a in AXES))

    def freshness_snapshot(self, now):
        age=lambda stamp:None if stamp is None else now-stamp
        return dict(bus_age=age(self.bus_at), legacy_age=age(self.legacy_at),
                    axes={str(a):dict(raw_age=age(self.off.raw_latest.get(a,(None,))[0]),
                        state_callback_age=age(self.state_times.get(a)),
                        state_acquisition_age=age(self.states.get(a,{}).get('feedback_receive_time')),
                        feedback_acquisition_age=age(self.samples.get(a,{}).get('receive_time')),
                        feedback_callback_age=age(self.sample_times.get(a))) for a in AXES})

    def phase(self, kind, sent, metadata, now):
        require(fresh(sent, now) and sent >= self.created and self.failure is None, 'Invalid/stale phase fence')
        if kind in ('A_START', 'C_START'):
            require(finite(metadata['observed']) and metadata['observed'] <= now,
                    'START observation cannot be in the future')
        if kind == 'A_START':
            require(self.a.operation_proved(1), 'A START lacks observed ENABLE reply')
        if kind == 'ARM':
            require(self.armed is None and self.fresh_all(now) and all(disabled(s) for s in self.states.values())
                    and self.a.discovery is not None and self.c26.discovery is not None
                    and self.capabilities.ready(now), 'ARM without fresh disabled discovery/capabilities')
            require(all(abs(self.samples[a]['position']-self.c['origins'][str(a)]) <= 25/65535+1e-8 for a in AXES),
                    'Entry origin changed before ARM')
            self.armed = sent
            self.previous = {a: (r['feedback_count'], r['receive_time']) for a, r in self.samples.items()}
        elif kind.startswith('C_'):
            require(kind == 'C_DISCOVERY' or self.armed is not None, 'C phase before ARM')
            self.c26.milestone(kind, sent, metadata)
            if kind == 'C_FD':
                self.off.begin_axis(3, sent, self.samples[3]['feedback_count'])
        elif kind.startswith('A_'):
            require(kind == 'A_DISCOVERY' or self.armed is not None, 'A phase before ARM')
            if kind == 'A_FD':
                c_off = self.off.axes[3]['matched']
                require(c_off is not None and self.c26.fd_reply is not None
                        and c_off['receive_time']+5 <= sent <= c_off['receive_time']+5.05,
                        'A FD without independently proved C-off plus5s')
                self.off.begin_axis(1, sent, self.samples[1]['feedback_count'])
                self.off.begin_axis(2, sent, self.samples[2]['feedback_count'])
            elif kind == 'A_OFF':
                a_off = self.off.axes[1]['matched']
                require(a_off is not None and self.a.operation_proved(2)
                        and sent <= metadata['producer_received'] <= now
                        and fresh(a_off['receive_time'], metadata['producer_received'])
                        and metadata['receive_time'] == a_off['receive_time'],
                        'A OFF notice without same-acquisition raw/typed off and reply')
                self.off.begin(sent, {a: self.samples[a]['feedback_count'] for a in AXES}, axes=())
            self.a.phase(kind, sent, metadata)
        else:
            raise ValueError('Unknown AC milestone')
        self.events.append(dict(type=kind+'_BOUND', phase_sent=sent, time=now))

    def abort(self, now, reason):
        self.fail(reason, now)
        if self.emergency is None:
            self.emergency = now
            self.off.begin(now, {a: self.samples[a]['feedback_count'] if a in self.samples else -1 for a in AXES})

    def tick(self, now):
        if self.off.failure:
            self.fail(self.off.failure, now)
        if self.armed is not None:
            require(self.fresh_all(now), 'ABC/broker/legacy freshness lost')
            require(self.emergency is not None or now <= self.armed+38., 'Fixed38s armed ceiling')
        if self.emergency is None and self.failure is None:
            self.capabilities.tick(now)
            self.a.tick(now)
            self.c26.tick(now)
            self.a.preparation(now)
            self.c26.preparation(now)
            if self.a.start is not None and self.c26.plan_started is not None:
                require(abs(self.a.start-self.c26.plan_started) <= .004, 'A/C GO skew exceeds4ms')
            if self.a.start is not None:
                require(self.a.off_notice is not None or now <= self.a.start+31.5, 'A off proof deadline31.5s')
            c_off = self.off.axes[3]['matched']
            if c_off is not None and now > c_off['receive_time']+5.05:
                require(self.a.fd_wire is not None and self.a.fd_wire <= c_off['receive_time']+5.05,
                        'A actual FD late after C-off+5.05s')
        if self.off.fence is not None:
            stopped = self.fresh_all(now) and all(disabled(s) for s in self.states.values())
            if self.off.tail(now, stopped):
                self.finished = now

    def report(self):
        return dict(failure=self.failure, armed=self.armed, emergency=self.emergency, finished=self.finished,
                    a=self.a.report(), c=self.c26.report(), off=self.off.report(),
                    peaks=copy.deepcopy(self.peaks), feedback_checked=dict(self.checked),
                    native_checked=dict(self.native_checked), events=copy.deepcopy(self.events),
                    initial_raw_discarded=copy.deepcopy(self.initial_raw_discarded),
                    startup_feedback_discarded=copy.deepcopy(self.startup_feedback_discarded),
                    capabilities=self.capabilities.report(),
                    failure_evidence=copy.deepcopy(self.failure_evidence),
                    emergency_feedback_gaps=copy.deepcopy(self.emergency_feedback_gaps),
                    legacy_capability_traffic=copy.deepcopy(self.legacy_capability_traffic),
                    hardware_qualification=False)
