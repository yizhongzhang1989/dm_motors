#!/usr/bin/env python3
"""Run a finite MIT identification plan, recording acquisition and wire evidence.

No motion thresholds are imposed. Normal completion explicitly stops the planned
axes. Abnormal termination withdraws this experiment's output without disabling.
Only a fresh, idle, disabled hardware rig can be started by this tool.
"""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

from bilateral.capability_handshake import read_capabilities, DEADLINE_ERROR
from bilateral.record_only import load_output_observation_type, output_observation_problem


ROOT = Path(__file__).resolve().parents[2]
RECORDER = Path(__file__).parent / 'bilateral/record_only.py'


def load_plan(path):
    with path.open() as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != ['time', 'axis', 'position', 'velocity', 'kp', 'kd', 'torque']:
            raise ValueError('Invalid plan header')
        rows = [{key: float(value) for key, value in row.items()} for row in reader]
    axes = {}
    for row in rows:
        if not all(math.isfinite(value) for value in row.values()):
            raise ValueError('Plan values must be finite')
        axis = int(row['axis'])
        if axis not in (1, 2, 3) or axis != row['axis']:
            raise ValueError('Invalid axis')
        previous = axes.setdefault(axis, [])
        if row['time'] < 0 or (previous and row['time'] <= previous[-1]['time']):
            raise ValueError('Times must increase on each axis')
        previous.append(row)
    ends = {items[-1]['time'] for items in axes.values()}
    if not axes or len(ends) != 1 or next(iter(ends)) <= 0 or any(
            len(items) < 2 or items[0]['time'] != 0 for items in axes.values()):
        raise ValueError('Every axis must span the same positive duration from time zero')
    return axes, next(iter(ends))


def recording_issues(report, producer, axes, source, start, duration, output_required=False):
    """Qualify coverage, not just continuity within a late-starting recorder."""
    issues = list(report.get('quality_issues', []))
    if not report.get('success') or not report.get('qualified'):
        issues.append('Recorder did not finish with qualified stream continuity')
    end = start + duration

    def covers(span, label, scale=1.):
        first, last = span.get('first'), span.get('last')
        if first is None or last is None or not (
                math.isfinite(first) and math.isfinite(last) and first * scale <= start <= end <= last * scale):
            issues.append(label + ': recording does not cover the planned motion window')

    for axis in (1, 2, 3):
        feedback = report.get('feedback_evidence', {}).get(str(axis), {})
        covers(feedback.get('receive_time', {}).get('steady', {}), f'axis {axis} feedback')
        covers(report.get('streams', {}).get(f'state:{axis}:/motor_{axis}/state', {}), f'axis {axis} state')
    for direction in ('RX', 'TX'):
        covers(report.get('clock_evidence', {}).get(f'wire:all:{direction}:received_steady', {}),
               'CAN ' + direction, 1e-9)
    for axis in axes:
        sent = producer.get('axes', {}).get(str(axis), {})
        expected = sent.get('arm_commands', 0) + sent.get('plan_commands', 0)
        observed = report.get('source_evidence', {}).get(f'{axis}:{source}', {}).get('sequence', {}).get('producer', {})
        first = observed.get('first', 0)
        if not 1 <= first <= sent.get('arm_commands', 0) or (
                observed.get('last'), observed.get('count')) != (expected, expected - first + 1):
            issues.append(f'axis {axis}: recorder does not contain every published target from GO to completion')
    if output_required:
        # Edge allowance retains the existing preparation freshness bound;
        # interior coverage has the stricter 20ms limit needed for this new
        # measurement protocol. Neither is a device sampling-time claim.
        edge_tolerance, gap_limit = .1, .02
        observed = report.get('output_position_evidence', {}).get('2:' + source, {})
        span = observed.get('rx_steady', {})
        first, last = span.get('first'), span.get('last')
        if report.get('output_observation_axes') != [2] or not observed.get('valid_rows') or \
           first is None or last is None or first*1e-9 > start or last*1e-9 < end-edge_tolerance or \
           observed.get('max_rx_gap_s', math.inf) > gap_limit:
            issues.append('output81: missing source-bound RX coverage (100ms final-edge allowance; 20ms maximum interior gap)')
        identities = observed.get('identities', [])
        if len(identities) != 1 or any(x.get('motor_id') != 2 or x.get('source_id') != source or
                x.get('register_address') != 81 or x.get('sensor') != 'output_encoder' for x in identities):
            issues.append('output81: missing/changed output encoder identity')
        motor_identities = report.get('state_evidence', {}).get('2', {}).get('identities', [])
        if len(identities) == 1 and (len(motor_identities) != 1 or any(
                identities[0].get(observation_field) != motor_identities[0].get(state_field)
                for observation_field, state_field in (('direction', 'direction'),
                    ('software_offset', 'software_offset'), ('mapping_p', 'pmax'),
                    ('mapping_v', 'vmax'), ('mapping_t', 'tmax')))):
            issues.append('output81: observation mapping metadata differs from motor state')
        bus_epoch = report.get('bus_evidence', {}).get('epoch', {})
        if len(identities) == 1 and (not bus_epoch or
                bus_epoch.get('first') != bus_epoch.get('last') or
                identities[0].get('bus_epoch') != bus_epoch.get('first')):
            issues.append('output81: observation bus epoch differs from recorded bus')
        counts = observed.get('observation_id', {}).get('value', {})
        if observed.get('timestamp_regressions_or_duplicates') or counts.get('backwards') or counts.get('duplicates'):
            issues.append('output81: observation ID replay/reset or nonincreasing RX time')
        completions = observed.get('completed_sequence', {}).get('value', {})
        if not completions or completions.get('backwards') or completions.get('duplicates') or completions.get('missing'):
            issues.append('output81: valid COMPLETE counter gap/replay/reset (missing completion record)')
        malformed = [name for name, count in observed.get('problems', {}).items()
                     if count and name != 'not a valid completed output observation']
        if malformed:
            issues.append('output81: malformed recorded observation: ' + ', '.join(sorted(malformed)))
    return issues


class Rig:
    def __init__(self, output, output_required=False):
        # Resolve the optional type before ROS initialization or any operation.
        output_observation_type = load_output_observation_type(output_required)
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from dm_motor_control.topic_client import motor_topics
        from dm_motor_interfaces.msg import MotorState, BilateralState, MotorPositionObservation
        from can_bus.msg import Status, Frame
        from rosidl_runtime_py.convert import message_to_ordereddict
        self.rclpy = rclpy
        self.convert = message_to_ordereddict
        rclpy.init()
        self.node = Node('rig_identification_supervisor', start_parameter_services=False)
        self.output = output
        self.source = 'identify_' + uuid.uuid4().hex
        self.states, self.received = {}, {}
        self.command_rejection = None
        self.first_target_ack, self.wire_targets, self.observations = {}, {}, {}
        self.output_observations = {}
        self.bilateral, self.bus = None, None
        self.topics = {axis: motor_topics(self.node, f'/motor_{axis}') for axis in (1, 2, 3)}
        for axis, topics in self.topics.items():
            topics.client_id = self.source
            topics.sequence = 1000000000  # Control IDs are separate from producer target IDs.
            topics.target_listener = lambda message, axis=axis: self.target_reply(axis, message)
        quality = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscriptions = [self.node.create_subscription(MotorState, f'/motor_{axis}/state',
            lambda msg, axis=axis: self.receive(axis, msg), quality) for axis in (1, 2, 3)]
        self.subscriptions += [self.node.create_subscription(BilateralState, '/bilateral_control/state',
            lambda msg: self.receive('bilateral', msg), quality),
            self.node.create_subscription(Status, '/can/main/status',
            lambda msg: self.receive('bus', msg), quality)]
        self.subscriptions.append(self.node.create_subscription(Frame, '/can/main/tx_observed',
            self.wire, QoSProfile(depth=1024, reliability=ReliabilityPolicy.RELIABLE)))
        self.subscriptions += [self.node.create_subscription(MotorPositionObservation,
            f'/motor_{axis}/position_observation', lambda msg, axis=axis:
            self.observations.__setitem__(axis, msg), quality) for axis in (1, 2, 3)]
        if output_required:
            self.subscriptions.append(self.node.create_subscription(output_observation_type,
                '/motor_2/output_position_observation',
                lambda msg: self.output_observations.__setitem__(2, msg), quality))
        self.children = []
        self.events = (output / 'events.jsonl').open('x')

    def receive(self, key, msg):
        if isinstance(key, int):
            self.states[key] = msg
        else:
            setattr(self, key, msg)
        self.received[key] = time.monotonic()

    def target_reply(self, axis, message):
        if message.success:
            self.first_target_ack.setdefault(axis, message.target_sequence)
        if not message.success:
            # At equal 500 Hz rates, jitter can place two valid targets before
            # one driver tick. Latest-target replacement is intentional, and
            # the full reply stream preserves its count for timing analysis.
            if message.message != 'Superseded by a newer target before the control cycle.':
                self.command_rejection = message.message

    def wire(self, message):
        if message.can_id not in self.states or message.length != 8 or message.fd or message.error:
            return
        data = bytes(message.data[:8])
        if data[:7] == b'\xff' * 7:
            return  # ENABLE, DISABLE, ZERO are not MIT targets.
        axis = message.can_id
        state = self.states[axis]
        raw = ((data[0] << 8) | data[1], (data[2] << 4) | (data[3] >> 4),
               ((data[3] & 15) << 8) | data[4], (data[5] << 4) | (data[6] >> 4),
               ((data[6] & 15) << 8) | data[7])
        decoded = (raw[0] * 2 * state.pmax / 65535 - state.pmax,
                   raw[1] * 2 * state.vmax / 4095 - state.vmax,
                   raw[2] * 500 / 4095, raw[3] * 5 / 4095,
                   raw[4] * 2 * state.tmax / 4095 - state.tmax)
        self.wire_targets[axis] = (message.received_steady * 1e-9, decoded)

    def prepared(self, axes, after, native_required, output_required=False):
        """A recorder subscription is not evidence that a motor received a target."""
        if output_required and (set(axes) != {2} or native_required):
            return False
        if not self.fresh():
            return False
        now = time.monotonic()
        for axis, rows in axes.items():
            state = self.states[axis]
            ack = self.first_target_ack.get(axis)
            if ack is None or state.applied_target_sequence < ack or state.active_source != self.source or \
               state.phase != 2 or state.status != 1 or state.output_inhibited or abs(state.velocity) > .1:
                return False
            first = rows[0]
            expected = (state.direction * (first['position'] - state.software_offset),
                        state.direction * first['velocity'], first['kp'], first['kd'],
                        state.direction * first['torque'])
            target = state.active_target
            if any(abs(getattr(target, field) - first[field]) > 1e-9
                   for field in ('position', 'velocity', 'kp', 'kd', 'torque')):
                return False
            stamp, actual = self.wire_targets.get(axis, (0, ()))
            steps = (2 * state.pmax / 65535, 2 * state.vmax / 4095,
                     500 / 4095, 5 / 4095, 2 * state.tmax / 4095)
            if stamp <= after or not 0 <= now - stamp < .05 or len(actual) != 5 or any(
                    abs(a - b) > step * 1.01 for a, b, step in zip(actual, expected, steps)):
                return False
            if native_required:
                observation = self.observations.get(axis)
                if observation is None or not observation.valid or observation.source_id != self.source or \
                   hasattr(observation, 'output_position') or getattr(observation, 'register_address', 80) != 80 or \
                   observation.tx_steady * 1e-9 <= after or not 0 <= now - observation.rx_steady * 1e-9 < .1:
                    return False
            if output_required:
                observation = self.output_observations.get(axis)
                bus = getattr(self, 'bus', None)
                if observation is None or output_observation_problem(observation, axis, self.source) or \
                   bus is None or observation.bus_epoch != bus.epoch or \
                   observation.tx_steady * 1e-9 <= after or not 0 <= now - observation.rx_steady * 1e-9 < .1 or \
                   observation.completed_steady * 1e-9 > now or \
                   (observation.direction, observation.software_offset, observation.mapping_p,
                    observation.mapping_v, observation.mapping_t) != \
                   (state.direction, state.software_offset, state.pmax, state.vmax, state.tmax):
                    return False
        return True

    def event(self, event, **values):
        self.events.write(json.dumps(dict(event=event, time=time.monotonic(), **values)) + '\n')
        self.events.flush()

    def pump(self):
        self.rclpy.spin_once(self.node, timeout_sec=.001)
        for child in self.children:
            try:
                while True:
                    data = os.read(child['process'].stdout.fileno(), 65536)
                    if not data:
                        break
                    child['buffer'] += data
            except BlockingIOError:
                pass
            while b'\n' in child['buffer']:
                line, child['buffer'] = child['buffer'].split(b'\n', 1)
                item = json.loads(line)
                child['messages'].append(item)
                self.event(child['name'], message=item)

    def wait(self, predicate, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.pump()
            if predicate():
                return
        raise TimeoutError('Identification supervisor deadline exceeded')

    def call(self, axis, endpoint, request, deadline=None):
        def available(limit):
            if deadline is None:
                return limit
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(DEADLINE_ERROR)
            return min(limit, remaining)

        client = self.topics[axis].endpoint(endpoint)
        self.wait(client.is_ready, available(8))
        available(2)
        self.event('REQUEST', axis=axis, endpoint=endpoint)
        available(2)
        future = client.call_async(request)
        self.wait(future.done, available(2))
        available(2)
        reply = future.result()
        self.event('REPLY', axis=axis, endpoint=endpoint, reply=self.convert(reply))
        if not reply.success:
            raise RuntimeError(f'Axis {axis}: {reply.message}')
        return reply

    def fresh(self):
        now = time.monotonic()
        return len(self.states) == 3 and all(
            state.feedback_fresh and state.ready and state.absolute_position_valid and
            0 <= now - state.feedback_receive_time < .1 and
            now - self.received[axis] < .1 for axis, state in self.states.items())

    def snapshot(self):
        return {str(axis): self.convert(state) for axis, state in self.states.items()}

    def spawn(self, name, command):
        error = (self.output / (name + '-stderr.log')).open('wb')
        process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                   stderr=error, start_new_session=True)
        os.set_blocking(process.stdout.fileno(), False)
        child = dict(name=name, process=process, buffer=b'', messages=[], error=error)
        self.children.append(child)
        return child

    @staticmethod
    def message(child, kind):
        return next((msg for msg in reversed(child['messages']) if msg.get('type') == kind), None)

    @staticmethod
    def send(child, text):
        child['process'].stdin.write(text.encode())
        child['process'].stdin.flush()

    def close(self):
        for child in self.children:
            child['error'].close()
        self.events.close()
        self.node.destroy_node()
        self.rclpy.shutdown()


def execute(plan, binary, output, native_required=False, output_required=False):
    from dm_motor_interfaces.msg import MotorRequest
    axes, duration = load_plan(plan)
    if output_required and (set(axes) != {2} or native_required):
        raise ValueError('Output81 requires only planned B and cannot share the native80 observation slot')
    output.mkdir()
    rig = Rig(output, output_required)
    producer = recorder = None
    activated, completed, stopped = [], False, False
    result = dict(success=False, planned_duration=duration, source=rig.source,
                  physical_outcome='not_evaluated', preparation_native_required=native_required,
                  preparation_output81_required=output_required,
                  output81_recording_contract=({'axis': 2, 'register_address': 81, 'sensor': 'output_encoder',
                    'edge_allowance_s': .1, 'maximum_interior_rx_gap_s': .02,
                    'device_sample_time_known': False, 'physical_output_accuracy_validated': False}
                    if output_required else None),
                  plan_sha256=hashlib.sha256(plan.read_bytes()).hexdigest(),
                  binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
                  build_info=json.loads(subprocess.check_output([str(binary), '--build-info'])))
    config_directory = output / 'config'
    config_directory.mkdir()
    result['config_files'] = {}
    for path in sorted((ROOT / 'config').glob('*.yaml')):
        data = path.read_bytes()
        (config_directory / path.name).write_bytes(data)
        result['config_files'][str(path)] = hashlib.sha256(data).hexdigest()
    # Record actual running driver/controller executables and parameter files,
    # independently of the producer build. Only public process arguments are read.
    result['runtime'] = []
    for process in Path('/proc').iterdir():
        if not process.name.isdecimal():
            continue
        try:
            args = (process / 'cmdline').read_bytes().decode().strip('\0').split('\0')
            if not args or Path(args[0]).name not in ('motor_node', 'bilateral_control_node', 'can_bus_node'):
                continue
            environment = dict(item.split(b'=', 1) for item in
                (process / 'environ').read_bytes().split(b'\0') if b'=' in item)
            if environment.get(b'ROS_DOMAIN_ID', b'0').decode() != os.environ.get('ROS_DOMAIN_ID', '0'):
                continue
            binary_path = (process / 'exe').resolve()
            record = dict(pid=int(process.name), args=args, binary=str(binary_path),
                          sha256=hashlib.sha256(binary_path.read_bytes()).hexdigest())
            if '--params-file' in args:
                path = Path(args[args.index('--params-file') + 1])
                record['parameters'] = path.read_text()
                record['parameters_sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
            result['runtime'].append(record)
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
    (output / 'plan.csv').write_bytes(plan.read_bytes())
    result['supervisor_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    result['recorder_sha256'] = hashlib.sha256(RECORDER.read_bytes()).hexdigest()
    try:
        rig.wait(lambda: rig.fresh() and rig.bilateral is not None and rig.bus is not None, 10)
        if not rig.bus.ready or rig.bilateral.phase not in (0, 5) or not rig.bilateral.stop_confirmed:
            raise RuntimeError('Rig bus/controller is not idle')
        if any(s.simulated or s.motor_id != axis or s.mode != 1 or s.phase != 0 or s.status != 0 or
               s.active_source or s.task_active for axis, s in rig.states.items()):
            raise RuntimeError('All hardware axes must start freshly disabled without another source')
        result['before'] = rig.snapshot()
        identity_fields = ('motor_id', 'master_id', 'mode', 'simulated', 'direction',
                           'software_offset', 'pmax', 'vmax', 'tmax')
        identities = {axis: tuple(getattr(state, field) for field in identity_fields)
                      for axis, state in rig.states.items()}
        result['capabilities'] = {}
        def capability_event(record):
            fields = dict(record)
            name, stamp = fields.pop('event'), fields.pop('time')
            rig.event(name, handshake_time=stamp, **fields)

        capabilities = read_capabilities(axes,
            lambda axis, deadline: rig.call(axis, 'get_capabilities', MotorRequest(), deadline),
            rig.pump, time.monotonic, capability_event)
        for axis, rows in axes.items():
            reply = capabilities[axis]
            result['capabilities'][str(axis)] = rig.convert(reply)
            state = rig.states[axis]
            first = rows[0]
            if first['velocity'] != 0 or first['torque'] != 0 or (
                    first['kp'] > 0 and abs(first['position'] - state.position) > .01):
                raise ValueError('Preparation must be stationary and hold the current position')
            for row in rows:
                if abs(state.direction * (row['position'] - state.software_offset)) > state.pmax or \
                   abs(row['velocity']) > state.vmax or abs(row['torque']) > state.tmax or \
                   not 0 <= row['kp'] <= 500 or not 0 <= row['kd'] <= 5:
                    raise ValueError(f'Axis {axis} plan exceeds confirmed native encoding range')
        recorder_command = [sys.executable, str(RECORDER), '--output', str(output),
            '--duration', str(duration + 60), '--target-source', rig.source,
            '--target-axes', *(str(axis) for axis in axes)]
        if output_required:
            recorder_command += ['--output-observation-axes', '2']
        recorder = rig.spawn('recorder', recorder_command)
        rig.wait(lambda: rig.message(recorder, 'READY'), 10)
        producer = rig.spawn('producer', [str(binary), '--plan', str(output / 'plan.csv'),
            '--client', rig.source, '--commands', str(output / 'commands.jsonl'),
            '--summary', str(output / 'producer-summary.json')])
        rig.wait(lambda: rig.message(producer, 'READY'), 10)
        for axis in axes:
            activated.append(axis)  # Account for an accepted ENABLE whose reply is lost.
            rig.call(axis, 'operation', MotorRequest(operation=MotorRequest.ENABLE))
        rig.wait(lambda: rig.fresh() and all(rig.states[axis].phase == 2 and
                  rig.states[axis].status == 1 for axis in axes))
        arm_time = time.monotonic()
        rig.send(producer, 'ARM\n')
        rig.wait(lambda: rig.prepared(axes, arm_time, native_required, output_required) and
                 rig.message(recorder, 'TARGETS_READY') and
                 (not output_required or rig.message(recorder, 'OUTPUT_OBSERVATIONS_READY')), 8)
        result['preparation'] = dict(confirmed=time.monotonic(), after_arm=arm_time,
            states=rig.snapshot(), wire={str(axis): rig.wire_targets[axis] for axis in axes},
            target_ack=rig.first_target_ack,
            recorder=rig.message(recorder, 'TARGETS_READY'),
            observations={str(axis): rig.convert(rig.observations[axis]) for axis in axes
                          if axis in rig.observations},
            output_observations={str(axis): rig.convert(rig.output_observations[axis]) for axis in axes
                                 if axis in rig.output_observations})
        rig.event('PREPARATION_CONFIRMED', axes=sorted(axes), native_required=native_required,
                  output81_required=output_required)
        rig.send(producer, 'GO\n')
        rig.wait(lambda: rig.message(producer, 'START'), 3)
        result['start'] = rig.message(producer, 'START')['started']
        print(json.dumps(dict(event='RUNNING', output=str(output), duration=duration)), flush=True)
        deadline = time.monotonic() + duration + 3
        while not rig.message(producer, 'DONE'):
            rig.pump()
            if rig.message(producer, 'DONE'):
                break
            if producer['process'].poll() is not None and not rig.message(producer, 'DONE'):
                raise RuntimeError('Producer exited without a result')
            if recorder['process'].poll() is not None:
                raise RuntimeError('Recorder exited during the experiment')
            if not rig.fresh():
                raise RuntimeError('Acquisition became stale; withdrawing output')
            if any(rig.states[axis].phase != 2 or rig.states[axis].status != 1 for axis in axes):
                raise RuntimeError('A device left enabled state; experiment incomplete')
            if time.monotonic() - result['start'] < duration and any(
                    rig.states[axis].output_inhibited for axis in axes):
                raise RuntimeError('A driver withdrew output during the planned trajectory')
            if any(tuple(getattr(state, field) for field in identity_fields) != identities[axis]
                   for axis, state in rig.states.items()):
                raise RuntimeError('Hardware identity or coordinates changed during the experiment')
            if time.monotonic() - result['start'] > .1 and any(
                    rig.states[axis].active_source != rig.source and not (
                        time.monotonic() - result['start'] >= duration and
                        rig.states[axis].output_inhibited and not rig.states[axis].active_source)
                    for axis in axes):
                raise RuntimeError('Another control source replaced the experiment')
            if rig.command_rejection:
                raise RuntimeError('Experiment target rejected: ' + rig.command_rejection)
            if time.monotonic() > deadline:
                raise TimeoutError('Producer exceeded planned duration')
        result['producer'] = rig.message(producer, 'DONE')
        if not result['producer']['success']:
            raise RuntimeError('Producer failed: ' + result['producer']['reason'])
        completed = True
        # A declared observation tail verifies the producer withdrew its output
        # while the driver retained enable. This is part of the planned run.
        try:
            rig.wait(lambda: rig.fresh() and all(rig.states[axis].phase == 2 and
                rig.states[axis].status == 1 and rig.states[axis].output_inhibited for axis in axes), 1)
            result['neutral_verified'] = True
        except TimeoutError:
            result['neutral_verified'] = False
        result['neutral_tail'] = rig.snapshot()
        fence = time.monotonic()
        rig.event('PLANNED_STOP', reason='Finite plan completed', axes=sorted(axes))
        for axis in axes:
            try:
                rig.call(axis, 'operation', MotorRequest(operation=MotorRequest.DISABLE))
            except Exception as error:
                result.setdefault('stop_request_errors', {})[str(axis)] = repr(error)
        rig.wait(lambda: rig.fresh() and all(rig.states[axis].phase == 0 and
            rig.states[axis].status == 0 and rig.states[axis].feedback_receive_time > fence
            for axis in axes), 5)
        stopped = True
        result['success'] = result['neutral_verified']
    except (Exception, KeyboardInterrupt) as error:
        result['error'] = repr(error)
        rig.event('INCOMPLETE', reason=repr(error))
    finally:
        if producer and producer['process'].poll() is None:
            try:
                rig.send(producer, 'ABORT\n')
                rig.wait(lambda: producer['process'].poll() is not None, 2)
            except Exception as error:
                result['producer_cleanup_error'] = repr(error)
                producer['process'].terminate()
        if not completed:
            for axis in activated:
                try:
                    rig.topics[axis].sequence = max(rig.topics[axis].sequence, (1 << 62) + 100)
                    rig.call(axis, 'operation', MotorRequest(operation=MotorRequest.NEUTRAL))
                except Exception as error:
                    result.setdefault('neutral_errors', {})[str(axis)] = repr(error)
            if activated:
                until = time.monotonic() + .2
                rig.wait(lambda: time.monotonic() >= until, 1)
        result.update(completed=completed, stop_confirmed=stopped, after=rig.snapshot())
        if recorder and recorder['process'].poll() is None:
            try:
                rig.send(recorder, 'FINISH\n')
                rig.wait(lambda: recorder['process'].poll() is not None, 5)
            except Exception as error:
                result['recorder_cleanup_error'] = repr(error)
                recorder['process'].terminate()
                result['success'] = False
        if recorder:
            report = output / 'recorder-result.json'
            try:
                result['recording'] = json.loads(report.read_text())
                if not isinstance(result['recording'], dict):
                    raise ValueError('Recorder result must be an object')
            except (OSError, ValueError) as error:
                result['recording'] = {}
                result['recorder_result_error'] = repr(error)
            try:
                producer_report = json.loads((output / 'producer-summary.json').read_text())
                result['recording_issues'] = recording_issues(result['recording'], producer_report,
                    axes, rig.source, result['start'], duration, output_required) if completed else ['Trajectory did not complete']
            except (OSError, ValueError, KeyError) as error:
                result['recording_issues'] = ['Missing producer evidence: ' + repr(error)]
            result['recording_qualified'] = not result['recording_issues']
            result['success'] = bool(result['success'] and result['recording_qualified'])
        (output / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
        rig.close()
    print(json.dumps(dict(success=result['success'], output=str(output), error=result.get('error'))), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', type=Path, required=True)
    parser.add_argument('--stream-binary', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--execute', action='store_true')
    observations = parser.add_mutually_exclusive_group()
    observations.add_argument('--require-native80', action='store_true',
                        help='Require a fresh source-bound native position observation before GO')
    observations.add_argument('--require-output81', action='store_true',
                        help='Require the distinct output-encoder81 stream for planned B only; never use it as native80')
    args = parser.parse_args()
    axes, duration = load_plan(args.plan)
    if args.require_output81 and set(axes) != {2}:
        parser.error('--require-output81 is supported only when B is the sole planned axis')
    if not args.execute:
        print(json.dumps(dict(axes=sorted(axes), duration=duration, planned_stop=True)))
        return 0
    if args.output.exists() or not args.output.parent.is_dir():
        parser.error('A new output directory with an existing parent is required')
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    return 0 if execute(args.plan.resolve(), args.stream_binary.resolve(), args.output.resolve(),
                        args.require_native80, args.require_output81)['success'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
