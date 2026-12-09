#!/usr/bin/env python3
"""Read-only ROS recorder. Acquisition quality never sends motor commands."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import struct
import sys
import time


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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--protocol', choices=['sweep', 'release', 'long_variable', 'long_variable_pilot'], default='sweep')
    parser.add_argument('--duration', type=float, help='Recording deadline; FINISH ends earlier')
    parser.add_argument('--node-name', required=True, help='Exact source-bound unique recorder node name')
    parser.add_argument('--target-source', default='', help='Identify the experiment producer before GO')
    parser.add_argument('--target-axes', nargs='+', type=int, choices=(1, 2, 3))
    parser.add_argument('--output-observation-axes', nargs='+', type=int, choices=(2,),
                        help='Explicitly record the new typed output81 stream for planned B only')
    args = parser.parse_args()
    if bool(args.target_source) != bool(args.target_axes):
        parser.error('--target-source and --target-axes must be supplied together')
    if args.output_observation_axes and (args.output_observation_axes != [2] or args.target_axes != [2] or not args.target_source):
        parser.error('Output81 recording requires exactly planned B and its declared target source')
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error('Positive finite duration required')
    total_limit = args.duration if args.duration is not None else recording_duration(args.protocol)
    long_mode = args.protocol in ('long_variable', 'long_variable_pilot') or args.duration is not None
    args.output = args.output.expanduser().resolve()
    names = ['feedback', 'state', 'bilateral', 'targets', 'wire', 'bus', 'observations', 'control', 'replies']
    if args.output_observation_axes:
        names.append('output_observations')
    if not args.output.is_dir() or any((args.output / (name + '.jsonl')).exists() for name in names) or any(
            (args.output / name).exists() for name in ('recorder-result.json', 'message-schemas.json')):
        parser.error('Recorder requires an existing directory with no prior record files')

    if args.node_name != 'rig_recorder_' + args.target_source or not args.target_source.replace('_', '').isalnum():
        parser.error('Recorder node name must bind exactly to declared source')
    output_observation_type = load_output_observation_type(bool(args.output_observation_axes))
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from dm_motor_interfaces.msg import (MotorState, MotorFeedback, MotorSetpoint, BilateralState,
                                        MotorPositionObservation, MotorRequest, MotorReply)
    from can_bus.msg import Frame, Status
    from rosidl_runtime_py.convert import message_to_ordereddict
    rclpy.init()
    node = Node(args.node_name, start_parameter_services=False)
    files = {name: (args.output / (name + '.jsonl')).open('x') for name in names}
    counts = dict.fromkeys(names, 0)
    evidence = Evidence()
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
                reliable if suffix == 'target' else quality))
    for axis in args.output_observation_axes or ():
        topic = f'/motor_{axis}/output_position_observation'
        subscriptions.append(node.create_subscription(output_observation_type, topic,
            lambda msg, a=axis, t=topic: record('output_observations', msg, a, t), quality))
    for kind, message_type, topic in (
            ('bilateral', BilateralState, '/bilateral_control/state'), ('bus', Status, '/can/main/status')):
        subscriptions.append(node.create_subscription(message_type, topic,
            lambda msg, k=kind, t=topic: record(k, msg, topic=t), quality))
    for kind, topic in (('RX', '/can/main/rx'), ('TX', '/can/main/tx_observed')):
        subscriptions.append(node.create_subscription(Frame, topic,
            lambda msg, k=kind: wire(k, msg), reliable if long_mode else quality))

    os.set_blocking(sys.stdin.fileno(), False)
    boot, ready, end, error, request = time.monotonic(), False, None, '', b''
    targets_ready = False
    output_ready = False
    try:
        while time.monotonic() - boot < total_limit:
            rclpy.spin_once(node, timeout_sec=.001)
            if not ready and all((kind, axis) in seen for kind in ('state', 'feedback') for axis in (1, 2, 3)) and (
                    'bilateral', None) in seen and ('bus', None) in seen:
                ready = True
                print(json.dumps(dict(type='READY', recorder_node=args.node_name, target_qos_profile={'depth':reliable.depth,'reliability':int(reliable.reliability),'durability':int(reliable.durability)}, target_qos_origin='configured_subscription_profile')), flush=True)
            if args.target_source and not targets_ready and all(
                    f'{axis}:{args.target_source}' in evidence.sources for axis in args.target_axes):
                files['targets'].flush()  # Readiness is an observed and written target record.
                targets_ready = True
                print(json.dumps(dict(type='TARGETS_READY', source=args.target_source, recorder_node=args.node_name, targets_flushed=True, target_qos_profile={'depth':reliable.depth,'reliability':int(reliable.reliability),'durability':int(reliable.durability)},
                    first_sequences={str(axis): evidence.sources[f'{axis}:{args.target_source}']['sequence']['producer']['first']
                                     for axis in args.target_axes})), flush=True)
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
                    if request == b'FINISH\n' and end is None:
                        end = time.monotonic() + .3
                    elif len(request) > 128:
                        raise RuntimeError('invalid input')
            except BlockingIOError:
                pass
            if end is not None and time.monotonic() > end:
                break
        else:
            error = 'Recorder duration exceeded'
    except BaseException as failure:
        error = repr(failure)
    finally:
        for stream in files.values():
            stream.close()
        issues = evidence.quality()
        if not ready or error:
            issues.append(error or 'Recorder was not ready')
        result = dict(success=ready and not error, qualified=not issues, quality_issues=issues,
            qualification_scope='Observed stream continuity only; supervisor must qualify the planned motion window',
            error=error, counts=counts, started=boot, finished=time.monotonic(), protocol=args.protocol,
            max_total_duration_s=total_limit, wire_source_stamps=True, target_topics=target_topics,
            streams=evidence.streams, feedback_evidence=evidence.feedback, state_evidence=evidence.states,
            source_evidence=evidence.sources, clock_evidence=evidence.clocks, bus_evidence=evidence.bus_counters,
            output_observation_axes=args.output_observation_axes or [],
            output_position_evidence=evidence.output_observations,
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
