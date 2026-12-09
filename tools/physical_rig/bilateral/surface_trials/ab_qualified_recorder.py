#!/usr/bin/env python3
"""Read-only AB/C recorder with whole-history qualification before START.

Acquisition quality never sends motor commands. ROOT alone executes this draft.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import struct
import sys
import time


LEGACY_SOURCE = 'bilateral_b38c17e24969a0fc'


def controller_bindings(namespace, source):
    """An explicit new FQN/source plus the unchanged original b38 witness."""
    if type(namespace) is not str or not re.fullmatch(
            r'(?:/[A-Za-z_][A-Za-z0-9_]*)+', namespace) or namespace == '/bilateral_control':
        raise ValueError('A canonical absolute research controller namespace is required')
    if type(source) is not str or not 16 <= len(source) <= 128 or \
            not all(c.isascii() and (c.isalnum() or c in '_-.') for c in source) or \
            source == LEGACY_SOURCE:
        raise ValueError('A distinct research controller source is required')
    return [dict(topic=namespace + '/state', source=source, role='research'),
            dict(topic='/bilateral_control/state', source=LEGACY_SOURCE, role='original')]


class ControllerReadiness:
    """Two actual source-bound callbacks; this is not an IDLE/ownership proof."""
    def __init__(self, bindings):
        self.bindings = [dict(row) for row in bindings]
        self.first = {}
        self.unexpected = {}

    def observe(self, row):
        topic, source = row.get('topic'), row.get('controller_source')
        binding = next((b for b in self.bindings if b['topic'] == topic), None)
        if binding is None:
            return
        if source != binding['source']:
            values = self.unexpected.setdefault(topic, [])
            if source not in values:
                values.append(source)
            return
        host = row.get('host_time')
        if type(host) not in (int, float) or not math.isfinite(host) or host <= 0:
            return
        self.first.setdefault(topic, dict(source=source, host_time=host))

    def ready(self):
        return all(b['topic'] in self.first for b in self.bindings)

    def quality(self):
        return ['Unexpected controller source on ' + topic for topic in sorted(self.unexpected)]


def target_bindings(ab_source, c_source):
    """Exact research AB setpoints and a distinct producer's C-only targets."""
    for source in (ab_source, c_source):
        if type(source) is not str or not 16 <= len(source) <= 128 or \
                not all(x.isascii() and (x.isalnum() or x in '_-.') for x in source) or \
                source == LEGACY_SOURCE:
            raise ValueError('Explicit non-legacy AB and C target sources are required')
    if ab_source == c_source:
        raise ValueError('C target source must differ from the research AB source')
    return [dict(source=ab_source, axes=[1, 2]), dict(source=c_source, axes=[3])]


class JointTargetReadiness:
    """Readiness comes only from this recorder's actual target callbacks."""
    def __init__(self, bindings):
        self.bindings = [dict(source=row['source'], axes=list(row['axes'])) for row in bindings]
        self.observed = {}
        self.emitted = set()
        self.unexpected = set()

    def observe(self, row):
        axis, source = row.get('axis'), row.get('client_id')
        if type(axis) is not int:
            return
        selected = next((b for b in self.bindings if b['source'] == source and axis in b['axes']), None)
        suffix = 'setpoint' if axis in (1, 2) else 'target'
        if selected is None or row.get('topic') != f'/motor_{axis}/{suffix}':
            if axis in (1, 2, 3):
                self.unexpected.add((axis, str(source), str(row.get('topic'))))
            return
        if type(row.get('sequence')) is not int or row['sequence'] <= 0 or \
                type(row.get('host_time')) not in (int, float) or not math.isfinite(row['host_time']):
            return
        self.observed.setdefault((source, axis), dict(sequence=row['sequence'], host_time=row['host_time']))

    def drain_ready(self):
        result = []
        for binding in self.bindings:
            source, axes = binding['source'], binding['axes']
            if source in self.emitted or not all((source, axis) in self.observed for axis in axes):
                continue
            self.emitted.add(source)
            event = 'C_TARGETS_READY' if axes == [3] else 'TARGETS_READY'
            result.append(dict(type=event, source=source, axes=list(axes),
                first_sequences={str(axis): self.observed[(source, axis)]['sequence'] for axis in axes},
                first_host_times={str(axis): self.observed[(source, axis)]['host_time'] for axis in axes}))
        return result

    def quality(self):
        return ['Unexpected target source/axis/topic: ' + repr(row) for row in sorted(self.unexpected)]

    def snapshot(self):
        return [dict(source=row['source'], axes=list(row['axes'])) for row in self.bindings]


def load_output_observation_type(required):
    """Keep old native80 environments usable; the new type is explicit opt-in."""
    if not required:
        return None
    try:
        from dm_motor_interfaces.msg import MotorOutputPositionObservation
    except (ImportError, AttributeError) as error:
        raise RuntimeError('Output81 recording requires MotorOutputPositionObservation in the selected environment; no motor was enabled') from error
    return MotorOutputPositionObservation


def output_observation_problem(row, axis, source=None):
    """Validate the distinct raw output-encoder contract, never a native80 alias."""
    get = row.get if isinstance(row, dict) else lambda key, default=None: getattr(row, key, default)
    if not get('valid') or get('state') != 1:
        return 'not a valid completed output observation'
    if get('session_locked') is not False:
        return 'output observation acquired with a locked session'
    if get('motor_id') != axis or get('register_address') != 81 or get('sensor') != 'output_encoder':
        return 'wrong output encoder identity/register/sensor'
    if not isinstance(get('source_id'), str) or not get('source_id') or (source is not None and get('source_id') != source):
        return 'wrong output observation source'
    if get('device_sample_time_known') is not False:
        return 'unexpected device sampling-time claim'
    value, raw = get('output_position'), get('raw_value')
    if not isinstance(value, (int, float)) or not math.isfinite(value) or type(raw) is not int or not 0 <= raw <= 0xffffffff:
        return 'invalid raw output position'
    if struct.unpack('<f', struct.pack('<I', raw))[0] != value:
        return 'output position differs from raw float register'
    clocks = [get(k) for k in ('requested_steady', 'tx_steady', 'rx_steady', 'completed_steady')]
    if any(type(x) is not int or x <= 0 for x in clocks) or clocks != sorted(clocks):
        return 'invalid output observation clocks'
    if type(get('observation_id')) is not int or get('observation_id') <= 0 or type(get('observation_epoch')) is not int or get('observation_epoch') <= 0:
        return 'invalid output observation identity epoch'
    if type(get('bus_epoch')) is not int or get('bus_epoch') <= 0:
        return 'invalid output observation bus epoch'
    if type(get('completed_count')) is not int or get('completed_count') <= 0 or \
       type(get('missed_slots')) is not int or get('missed_slots') < 0:
        return 'invalid output observation cumulative counters'
    return None


def recording_duration(protocol):
    if protocol not in ('sweep', 'release', 'long_variable', 'long_variable_pilot'):
        raise ValueError('Unknown recording protocol')
    return 342.04 if protocol == 'long_variable' else 40.


def file_record(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return {'size': path.stat().st_size, 'sha256': digest.hexdigest()}


class Evidence:
    """Account for observed messages; planned-window qualification belongs to the supervisor."""
    def __init__(self):
        self.streams, self.feedback, self.states, self.sources = {}, {}, {}, {}
        self.clocks, self.schemas, self.bus_counters = {}, {}, {}
        self.output_observations = {}

    @staticmethod
    def span(table, key, value):
        record = table.setdefault(str(key), {'count': 0, 'first': value, 'last': value,
                                             'minimum': value, 'maximum': value, 'backwards': 0})
        record['count'] += 1
        record['backwards'] += int(value < record['last'])
        record['last'] = value
        record['minimum'] = min(record['minimum'], value)
        record['maximum'] = max(record['maximum'], value)
        return record

    @staticmethod
    def sequence(table, key, value):
        key = str(key)
        previous = table.get(key, {}).get('last')
        record = Evidence.span(table, key, value)
        record.setdefault('missing', 0)
        record.setdefault('duplicates', 0)
        if previous is not None:
            record['missing'] += max(0, value - previous - 1)
            record['duplicates'] += int(value == previous)
        return record

    def schema(self, message):
        key = message.__class__.__module__ + '.' + message.__class__.__name__
        if key not in self.schemas:
            self.schemas[key] = {
                'fields': message.get_fields_and_field_types(),
                'constants': {name: getattr(message, name) for name in dir(message)
                              if name.isupper() and isinstance(getattr(message, name), (int, float, str, bool))}}

    def record(self, kind, row):
        axis = str(row.get('axis', 'all'))
        stream = kind + ':' + axis + ':' + str(row.get('topic', row.get('kind', '')))
        self.span(self.streams, stream, row.get('host_time', row.get('host_ns', 0) * 1e-9))
        if kind == 'feedback':
            record = self.feedback.setdefault(axis, {'counter': {}, 'receive_time': {}, 'invalid_position': 0})
            self.sequence(record['counter'], 'feedback_count', row['feedback_count'])
            self.span(record['receive_time'], 'steady', row['receive_time'])
            record['invalid_position'] += int(not row.get('absolute_position_valid', True))
        elif kind == 'targets':
            key = axis + ':' + row.get('client_id', '')
            record = self.sources.setdefault(key, {'sequence': {}, 'topics': {}, 'time': {}})
            self.sequence(record['sequence'], 'producer', row['sequence'])
            topic = row.get('topic', '')
            record['topics'][topic] = record['topics'].get(topic, 0) + 1
            self.span(record['time'], 'host', row['host_time'])
        elif kind == 'state':
            record = self.states.setdefault(axis, {'counters': {}, 'identities': [], 'phases': {}})
            for name in ('feedback_count', 'rejected_commands', 'accepted_target_sequence',
                         'applied_target_sequence', 'control_cycle_count', 'deadline_misses'):
                if name in row:
                    self.span(record['counters'], name, row[name])
            identity = {name: row.get(name) for name in ('motor_id', 'mode', 'simulated', 'direction',
                        'software_offset', 'pmax', 'vmax', 'tmax')}
            if identity not in record['identities']:
                record['identities'].append(identity)
            phase = str(row['phase'])
            record['phases'][phase] = record['phases'].get(phase, 0) + 1
        elif kind in ('observations', 'output_observations'):
            # Keep raw observation indices and counters even when optional acquisition is absent.
            for name in ('observation_id', 'observation_epoch', 'bus_epoch', 'missed_slots', 'completed_count',
                         'requested_steady', 'tx_steady', 'rx_steady', 'completed_steady'):
                if name in row:
                    self.span(self.clocks, kind + ':' + axis + ':' + name, row[name])
            if kind == 'output_observations':
                key = axis + ':' + row.get('source_id', '')
                record = self.output_observations.setdefault(key, {
                    'rows': 0, 'valid_rows': 0, 'invalid_rows': 0, 'problems': {},
                    'identities': [], 'observation_id': {}, 'completed_sequence': {}, 'rx_steady': {},
                    'observation_id_gap_semantics': 'attempted slots; a busy request may consume an ID without publishing a message',
                    'cumulative_counters': {},
                    'max_rx_gap_s': 0., 'timestamp_regressions_or_duplicates': 0})
                record['rows'] += 1
                if type(row.get('observation_id')) is int and row['observation_id'] > 0:
                    # next_id() runs before a busy request can be refused, so
                    # ID gaps do not imply missing published observations.
                    self.sequence(record['observation_id'], 'value', row['observation_id'])
                for name in ('missed_slots', 'completed_count'):
                    if name in row:
                        self.span(record['cumulative_counters'], name, row[name])
                problem = output_observation_problem(row, int(axis))
                if problem:
                    record['invalid_rows'] += 1
                    record['problems'][problem] = record['problems'].get(problem, 0) + 1
                else:
                    record['valid_rows'] += 1
                    # This counter increments once per valid COMPLETE before
                    # publication, unlike IDs consumed by attempted slots.
                    self.sequence(record['completed_sequence'], 'value', row['completed_count'])
                    identity = {name: row.get(name) for name in ('motor_id', 'source_id',
                        'register_address', 'sensor', 'observation_epoch', 'bus_epoch', 'profile',
                        'direction', 'software_offset', 'mapping_p', 'mapping_v', 'mapping_t')}
                    if identity not in record['identities']:
                        record['identities'].append(identity)
                    previous = record['rx_steady'].get('last')
                    if previous is not None:
                        gap = (row['rx_steady'] - previous) * 1e-9
                        record['max_rx_gap_s'] = max(record['max_rx_gap_s'], gap)
                        record['timestamp_regressions_or_duplicates'] += int(gap <= 0)
                    # Keep a direct span here because supervisor coverage consumes
                    # the nanosecond RX clock, not callback publication times.
                    table = {'rx': record['rx_steady']} if record['rx_steady'] else {}
                    self.span(table, 'rx', row['rx_steady'])
                    record['rx_steady'] = table['rx']
                    record['mean_rx_interval_s'] = ((table['rx']['last'] - table['rx']['first']) * 1e-9 /
                                                   (table['rx']['count'] - 1)) if table['rx']['count'] > 1 else None
        elif kind == 'bus':
            for name in ('epoch', 'rx_count', 'tx_count', 'rejected', 'observer_dropped', 'observer_queue_depth'):
                if name in row:
                    self.span(self.bus_counters, name, row[name])
        for name in ('source_time', 'source_time_uncertainty', 'clock_before', 'clock_after',
                     'clock_ros_ns', 'source_stamp_ns', 'received_steady'):
            if name in row and isinstance(row[name], (int, float)):
                self.span(self.clocks, stream + ':' + name, row[name])

    def quality(self):
        issues = []
        for axis in ('1', '2', '3'):
            record = self.feedback.get(axis)
            if not record:
                issues.append('axis ' + axis + ': no raw feedback')
                continue
            counter = record['counter']['feedback_count']
            if counter['missing'] or counter['backwards'] or counter['duplicates']:
                issues.append('axis ' + axis + ': raw feedback counter gaps/replay/reset')
            if record['receive_time']['steady']['backwards'] or record['invalid_position']:
                issues.append('axis ' + axis + ': invalid raw feedback time/position evidence')
            if len(self.states.get(axis, {}).get('identities', [])) != 1:
                issues.append('axis ' + axis + ': missing or changed identity')
        for source, record in self.sources.items():
            counter = record['sequence']['producer']
            if counter['missing'] or counter['backwards'] or counter['duplicates']:
                issues.append(source + ': observed target sequence gaps/replay/reset')
        dropped = self.bus_counters.get('observer_dropped')
        if dropped and dropped['maximum'] > dropped['first']:
            issues.append('CAN observer dropped wire evidence during recording')
        return issues


def main():
    from ac_recorder_arm import RecordingArm
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--raw-capture-by-observers',action='store_true',
                        help='Raw IPC is retained by both independent observers; separately audited after stop')
    parser.add_argument('--protocol', choices=['sweep', 'release', 'long_variable', 'long_variable_pilot'], default='sweep')
    parser.add_argument('--duration', type=float, help='Recording deadline; FINISH ends earlier')
    parser.add_argument('--dedicated-wire', action='store_true',
                        help='Pinned independent C++ raw readers; recorder owns and reaps both')
    parser.add_argument('--target-source', default='', help='Identify the experiment producer before GO')
    parser.add_argument('--target-axes', nargs='+', type=int, choices=(1, 2, 3))
    parser.add_argument('--controller-namespace', required=True,
                        help='Absolute research controller FQN; original b38 is recorded separately')
    parser.add_argument('--controller-source', required=True,
                        help='Exact source read back from the new research controller')
    parser.add_argument('--c-target-source', required=True,
                        help='Distinct C-only finite producer source; only /motor_3/target can fill its barrier')
    parser.add_argument('--output-observation-axes', nargs='+', type=int, choices=(2,), default=[2],
                        help='Fixed B-only output81 subscription for this ordinary AB/C26 scope')
    args = parser.parse_args()
    try:
        controllers = ControllerReadiness(controller_bindings(args.controller_namespace, args.controller_source))
        targets = JointTargetReadiness(target_bindings(args.target_source, args.c_target_source))
    except ValueError as error:
        parser.error(str(error))
    if args.target_source != args.controller_source or args.target_axes != [1, 2] or args.output_observation_axes != [2]:
        parser.error('Ordinary recording requires exact research-source AB targets, a distinct C source, and B output81')
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error('Positive finite duration required')
    total_limit = args.duration if args.duration is not None else recording_duration(args.protocol)
    if args.dedicated_wire and args.raw_capture_by_observers:
        parser.error('Dedicated recorder readers and external capture are mutually exclusive')
    long_mode = args.protocol in ('long_variable', 'long_variable_pilot') or args.duration is not None
    args.output = args.output.expanduser().resolve()
    names = ['feedback', 'state', 'bilateral', 'targets', 'wire', 'bus', 'observations', 'control', 'replies', 'optional_submissions']
    if args.output_observation_axes:
        names.append('output_observations')
    if not args.output.is_dir() or any((args.output / (name + '.jsonl')).exists() for name in names) or any(
            (args.output / name).exists() for name in ('recorder-result.json', 'message-schemas.json')):
        parser.error('Recorder requires an existing directory with no prior record files')

    output_observation_type = load_output_observation_type(bool(args.output_observation_axes))
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from dm_motor_interfaces.msg import (MotorState, MotorFeedback, MotorSetpoint, BilateralState,
                                        MotorPositionObservation, MotorRequest, MotorReply)
    from can_bus.msg import Frame, Status, TxFrame
    from rosidl_runtime_py.convert import message_to_ordereddict
    rclpy.init()
    node = Node('rig_read_only_recorder', start_parameter_services=False)
    files = {name: (args.output / (name + '.jsonl')).open('x') for name in names}
    counts = dict.fromkeys(names, 0)
    evidence = Evidence()
    arm_recording = RecordingArm()
    seen, subscriptions = set(), []

    def emit(kind, row):
        files[kind].write(json.dumps(row, separators=(',', ':'), allow_nan=False) + '\n')
        counts[kind] += 1
        evidence.record(kind, row)

    def record(kind, message, axis=None, topic=None):
        evidence.schema(message)
        row = dict(host_time=time.monotonic(), **message_to_ordereddict(message))
        if axis is not None:
            row['axis'] = axis
        if topic is not None:
            row['topic'] = topic
        if kind in ('bilateral', 'bus'):
            before = time.monotonic()
            ros_ns = node.get_clock().now().nanoseconds
            after = time.monotonic()
            source_ns = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
            row.update(clock_before=before, clock_ros_ns=ros_ns, clock_after=after,
                       source_time=(before + after) / 2 + (source_ns - ros_ns) * 1e-9,
                       source_time_uncertainty=(after - before) / 2)
        emit(kind, row)
        arm_recording.observe(kind, row)
        if kind == 'bilateral':
            controllers.observe(row)
        if kind == 'targets':
            targets.observe(row)
        seen.add((kind, axis))

    def wire(kind, message):
        evidence.schema(message)
        emit('wire', dict(kind=kind, host_ns=time.monotonic_ns(), received_steady=message.received_steady,
             can_id=message.can_id, data_hex=bytes(message.data).hex(), length=message.length,
             fd=message.fd, extended=message.extended, rtr=message.rtr, error=message.error,
             source_stamp_ns=message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec))

    quality = QoSProfile(depth=4096, reliability=ReliabilityPolicy.BEST_EFFORT)
    reliable = QoSProfile(depth=4096, reliability=ReliabilityPolicy.RELIABLE)
    target_topics = []
    for axis in (1, 2, 3):
        for kind, message_type, suffix in (
                ('feedback', MotorFeedback, 'feedback'), ('state', MotorState, 'state'),
                ('targets', MotorSetpoint, 'target'), ('targets', MotorSetpoint, 'setpoint'),
                ('observations', MotorPositionObservation, 'position_observation'),
                ('control', MotorRequest, 'control'), ('replies', MotorReply, 'control_result')):
            topic = f'/motor_{axis}/{suffix}'
            if kind == 'targets':
                target_topics.append(topic)
            subscriptions.append(node.create_subscription(message_type, topic,
                lambda msg, k=kind, a=axis, t=topic: record(k, msg, a, t),
                reliable if suffix in ('target', 'feedback') else quality))
    for axis in args.output_observation_axes or ():
        topic = f'/motor_{axis}/output_position_observation'
        subscriptions.append(node.create_subscription(output_observation_type, topic,
            lambda msg, a=axis, t=topic: record('output_observations', msg, a, t), quality))
    for kind, message_type, topic in (
            *[('bilateral', BilateralState, b['topic']) for b in controllers.bindings],
            ('bus', Status, '/can/main/status')):
        subscriptions.append(node.create_subscription(message_type, topic,
            lambda msg, k=kind, t=topic: record(k, msg, topic=t), quality))
    # Preserve the driver's submission clock separately from broker TX.
    # Read-only subscription; optional native requests only, no target traffic.
    subscriptions.append(node.create_subscription(TxFrame, '/can/main/tx',
        lambda msg: record('optional_submissions', msg, topic='/can/main/tx')
        if msg.priority == 3 else None, reliable))
    if not args.raw_capture_by_observers and not args.dedicated_wire:
        for kind, topic in (('RX', '/can/main/rx'), ('TX', '/can/main/tx_observed')):
            subscriptions.append(node.create_subscription(Frame, topic,
                lambda msg, k=kind: wire(k, msg), reliable if long_mode else quality))

    os.set_blocking(sys.stdin.fileno(), False)
    boot, ready, end, error, request = time.monotonic(), False, None, '', b''
    output_ready = False
    dedicated_wire = None
    wire_closure = None
    try:
        if args.dedicated_wire:
            from ab_recording_wire import RecordingWire
            evidence.schema(Frame())
            dedicated_wire = RecordingWire(emit)
        while time.monotonic() - boot < total_limit:
            if dedicated_wire is not None:
                dedicated_wire.drain()
            rclpy.spin_once(node, timeout_sec=.001)
            if not ready and all((kind, axis) in seen for kind in ('state', 'feedback') for axis in (1, 2, 3)) and \
                    controllers.ready() and ('bus', None) in seen and \
                    arm_recording.ready(evidence, controllers.quality()+targets.quality(), time.monotonic()) and \
                    (dedicated_wire is None or dedicated_wire.ready(time.monotonic())):
                ready = True
                print(json.dumps(dict(type='READY', controller_bindings=controllers.bindings,
                                      controller_first_callbacks=controllers.first)), flush=True)
            for event in targets.drain_ready():
                print(json.dumps(event, allow_nan=False), flush=True)
            if args.output_observation_axes and not output_ready and all(
                    evidence.output_observations.get(f'{axis}:{args.target_source}', {}).get('valid_rows', 0) > 0
                    for axis in args.output_observation_axes):
                output_ready = True
                print(json.dumps(dict(type='OUTPUT_OBSERVATIONS_READY', source=args.target_source,
                                      axes=args.output_observation_axes, register_address=81)), flush=True)
            try:
                data = os.read(sys.stdin.fileno(), 128)
                if not data and end is None:
                    end = time.monotonic() + .3
                elif data:
                    request += data
                    while b'\n' in request:
                        line, request = request.split(b'\n', 1)
                        if line == b'FINISH' and end is None:
                            end = time.monotonic() + .3
                        elif line.startswith(b'QUALIFY ') and end is None:
                            arm_recording.request(float(line[8:]), time.monotonic())
                        else:
                            raise RuntimeError('invalid input')
                    if len(request) > 128:raise RuntimeError('invalid input')
            except BlockingIOError:
                pass
            try:
                ack = arm_recording.poll(evidence, controllers.quality()+targets.quality(), time.monotonic())
            except ValueError as failure:
                # Refuse enable but keep recording the independent disabled tails.
                ack = None
                arm_recording.rejection = dict(type='ARM_RECORDING_REJECTED',
                    request_sent=arm_recording.requested, rejected_at=time.monotonic(), reason=str(failure))
                print(json.dumps(arm_recording.rejection), flush=True)
            if ack is not None:print(json.dumps(ack, allow_nan=False), flush=True)
            if end is not None and time.monotonic() > end:
                break
        else:
            error = 'Recorder duration exceeded'
    except BaseException as failure:
        error = repr(failure)
    finally:
        if dedicated_wire is not None:
            wire_closure = dedicated_wire.close()
            if not wire_closure['success']:
                error = error or 'Dedicated raw reader closure failed'
        for stream in files.values():
            stream.close()
        issues = evidence.quality()
        issues.extend(controllers.quality())
        issues.extend(targets.quality())
        if arm_recording.rejection:issues.append(arm_recording.rejection['reason'])
        if not ready or error:
            issues.append(error or 'Recorder was not ready')
        result = dict(success=ready and not error, qualified=not issues, quality_issues=issues,
            qualification_scope='Observed typed/source stream continuity only; independent raw capture and planned motion require separate audit',
            external_wire_capture=args.raw_capture_by_observers,
            dedicated_wire_capture=wire_closure,
            feedback_delivery='RELIABLE/depth4096/volatile',
            arm_recording_qualification=arm_recording.ack,
            arm_recording_rejection=arm_recording.rejection,
            error=error, counts=counts, started=boot, finished=time.monotonic(), protocol=args.protocol,
            max_total_duration_s=total_limit, wire_source_stamps=True, target_topics=target_topics,
            streams=evidence.streams, feedback_evidence=evidence.feedback, state_evidence=evidence.states,
            source_evidence=evidence.sources, clock_evidence=evidence.clocks, bus_evidence=evidence.bus_counters,
            output_observation_axes=args.output_observation_axes or [],
            output_position_evidence=evidence.output_observations,
            controller_bindings=controllers.bindings,
            controller_first_callbacks=controllers.first,
            unexpected_controller_sources=controllers.unexpected,
            target_bindings=targets.snapshot(), targets_ready=sorted(targets.emitted),
            target_first_callbacks={str(axis): dict(targets.observed[(binding['source'], axis)])
                for binding in targets.bindings for axis in binding['axes']
                if (binding['source'], axis) in targets.observed},
            source_map={str(axis): binding['source'] for binding in targets.bindings for axis in binding['axes']},
            recorder_sha256=file_record(Path(__file__))['sha256'])
        schema_path = args.output / 'message-schemas.json'
        schema_path.write_text(json.dumps(evidence.schemas, indent=2) + '\n')
        result['files'] = {path.name: file_record(path)
                           for path in [*(args.output / (name + '.jsonl') for name in names), schema_path]}
        with (args.output / 'recorder-result.json').open('x') as stream:
            stream.write(json.dumps(result, indent=2) + '\n')
        # Detailed evidence is in the result file, not a blocking multi-megabyte stdout response.
        print(json.dumps(dict(type='DONE', success=result['success'], qualified=result['qualified'],
                              error=error, counts=counts)), flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if result['success'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
