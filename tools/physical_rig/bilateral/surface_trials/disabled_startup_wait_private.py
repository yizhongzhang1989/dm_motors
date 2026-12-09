"""Run the actual node against scripted axes in a loopback-only ROS domain.

Usage: python3 this.py SOURCE BINARY OUTPUT
No motor driver or CAN broker is started. Independent state and fast feedback
streams exercise the gate immediately before ENABLE, not a model of the plant.
"""
from pathlib import Path
import hashlib
import json
import os
import struct
import sys
import time
import traceback

source, binary, directory = map(Path, sys.argv[1:4])
directory.mkdir()
sys.path.insert(0, str(source / 'test'))
from bilateral_fixture import FakeAxes, configure_test_environment
configure_test_environment(directory)
assert os.environ['ROS_DOMAIN_ID'] == '209'
import rclpy
from rclpy.node import Node
from dm_motor_interfaces.msg import BilateralState, MotorReply, MotorRequest
from std_srvs.srv import Trigger


class StatePublisher:
    def __init__(self, publisher, owner, axis):
        self.publisher, self.owner, self.axis = publisher, owner, axis

    def publish(self, message):
        message.velocity = self.owner.state_velocities[self.axis]
        self.publisher.publish(message)


class StartupAxes(FakeAxes):
    def __init__(self, node, directory, binary, overrides):
        self.state_velocities = [0., 0.]
        self.fast_velocities = [0., 0.]
        self.commanded_positions = [0., 0.]
        self.register_value = 100.
        self.operations = {}
        self.request_events, self.all_targets = [], []
        super().__init__(node, directory, binary, overrides=overrides,
                         feedback_transform=self.transform, kd_limit=5.)
        self.state_pub = [StatePublisher(p, self, i) for i, p in enumerate(self.state_pub)]

    def transform(self, axis, message):
        message.position = message.native_position = message.absolute_position = self.commanded_positions[axis]
        message.velocity = self.fast_velocities[axis]
        return message

    def request(self, axis, request):
        self.request_events.append((time.monotonic(), axis, request.kind, request.operation))
        if request.kind not in (MotorRequest.REGISTERS, MotorRequest.OPERATION_RESULT):
            return super().request(axis, request)
        assert not any(self.enabled), 'Register checks must occur while disabled'
        self.requests.append((request.kind, request.operation))
        reply = MotorReply()
        reply.header.stamp = self.node.get_clock().now().to_msg()
        reply.client_id, reply.request_id, reply.kind = request.client_id, request.request_id, request.kind
        reply.success = True
        if request.kind == MotorRequest.REGISTERS:
            assert list(request.addresses) == [0x20] and not request.write
            operation = 1000 + request.request_id
            self.operations[axis] = operation
            reply.operation_ids = [operation]
        else:
            assert request.operation_id == self.operations[axis]
            reply.state, reply.address = 1, 0x20
            reply.raw_value = struct.unpack('<I', struct.pack('<f', self.register_value))[0]
        self.reply_pub[axis].publish(reply)

    def target(self, axis, message):
        self.all_targets.append((time.monotonic(), axis, message.target))
        super().target(axis, message)

    def enables(self):
        return [row for row in self.request_events
                if row[2:] == (MotorRequest.OPERATION, MotorRequest.ENABLE)]

    def no_enable(self):
        assert not self.enables() and not any(self.enabled)
        assert not self.all_targets, 'No setpoint may be published before the disabled gate passes'


overrides = dict(
    config_file='/home/robot/Documents/dm_motors/config/bilateral_physical_rig.yaml',
    research_profile='surface_known_free_tunable_v1', control_mode='differential_torque',
    coupling_mode='bilateral', direction='1', required_velocity_bandwidth='100.0',
    known_free_follower_enabled='true', known_free_slave_damping_enabled='true',
    known_free_tracking_gain='40.0', known_free_lower_surface='-1.0', known_free_upper_surface='1.0',
    friction_compensation_enabled='false', friction_compensation_fraction='0.0',
    extra_viscous_a='0.0', extra_viscous_b='0.0', extra_viscous_velocity_limit='0.0',
    nearest_feedforward='false', spring_parallel_maxwell_stiffness='0.0',
    spring_parallel_maxwell_transition_time='0.02', common_velocity_high_frequency_ratio='1.0',
    common_velocity_transition_time='0.08', feedback_age='0.02', feedback_stop='0.04',
    pair_skew='0.005', target_validity='0.03', recovery_time='0.1', stiffness='20.0',
    local_damping='0.5', coupling_damping='0.25', spring_high_frequency_ratio='1.0',
    spring_transition_time='0.5')

cases = [(f'quiet_{axis}_{stream}_{sign}', axis, stream, sign, 'quiet')
         for axis in (0, 1) for stream in ('state', 'fast') for sign in (-1, 1)]
cases += [(name, 1, 'fast', -1, name) for name in
          ('timeout', 'stop', 'stale', 'fault', 'movement', 'bad_bandwidth', 'unchecked_reject', 'unchecked_quiet')]
rclpy.init()
node = Node('disabled_startup_wait_private', enable_rosout=False, start_parameter_services=False)
results, children = [], []
failure = None
try:
    for name, axis, stream, sign, action in cases:
        axes = None
        started = time.monotonic()
        try:
            params = dict(overrides)
            if action.startswith('unchecked'):
                params['required_velocity_bandwidth'] = '0.0'
            axes = StartupAxes(node, directory / name.replace('-', 'neg'), str(binary), params)
            speed = .06105006105006083 * sign
            if action != 'unchecked_quiet':
                (axes.state_velocities if stream == 'state' else axes.fast_velocities)[axis] = speed
            if action == 'bad_bandwidth':
                axes.register_value = 40.
            axes.wait(lambda: axes.states and axes.state.paired and axes.state.commands_ready)
            axes.hold(.10)
            dispatched = time.monotonic()
            response = axes.call(axes.start_client, Trigger.Request())
            if action == 'unchecked_reject':
                assert not response.success and 'stationary' in response.message
                axes.hold(.12)
                axes.no_enable()
            elif action == 'unchecked_quiet':
                assert response.success, response.message
                axes.wait(lambda: axes.state.phase == BilateralState.ACTIVE)
                assert len(axes.enables()) == 2
            else:
                assert response.success, response.message
                if action == 'bad_bandwidth':
                    axes.wait(lambda: axes.state.phase == BilateralState.FAULT)
                    assert 'differs from required' in axes.state.message
                    axes.no_enable()
                else:
                    axes.wait(lambda: axes.state.phase == BilateralState.ACQUIRING and
                              'Waiting for both motors stationary' in axes.state.message)
                    axes.hold(.12)
                    axes.no_enable()
                    quiet_at = None
                    if action == 'quiet':
                        quiet_at = time.monotonic()
                        axes.state_velocities[:] = axes.fast_velocities[:] = [0., 0.]
                        axes.wait(lambda: axes.state.phase == BilateralState.ACTIVE)
                        assert len(axes.enables()) == 2
                        assert min(row[0] for row in axes.enables()) >= quiet_at
                        axes.hold(.15)
                        targets = [v for t, _, v in axes.all_targets if t > quiet_at + .11]
                        assert targets and all(v.kp == 0. and v.kd in (.8, 1.3) for v in targets)
                    elif action == 'stop':
                        reply = axes.call(axes.stop_client, Trigger.Request())
                        assert reply.success
                        axes.wait(lambda: axes.state.stop_confirmed)
                        axes.state_velocities[:] = axes.fast_velocities[:] = [0., 0.]
                        axes.hold(.15)
                        axes.no_enable()
                    else:
                        if action == 'stale':
                            axes.feedback = False
                        elif action == 'fault':
                            axes.fault = True
                        elif action == 'movement':
                            axes.commanded_positions[axis] = .021
                        axes.wait(lambda: axes.state.phase == BilateralState.FAULT, timeout=3.5)
                        reason = axes.state.message
                        if action == 'timeout':
                            assert 'arming timed out' in reason
                            assert 3. <= time.monotonic() - dispatched < 3.5
                        if action == 'movement':
                            assert 'moved while arming' in reason
                        axes.no_enable()
            terminal_message = axes.state.message
            reply = axes.call(axes.stop_client, Trigger.Request())
            assert reply.success
            axes.wait(lambda: axes.state.stop_confirmed and not any(axes.enabled))
            results.append(dict(case=name, passed=True, terminal_message=terminal_message,
                                enable_count=len(axes.enables()), elapsed=time.monotonic()-started,
                                explicit_stop_confirmed=True, register_operations=len(axes.operations)))
        finally:
            if axes is not None:
                axes.close()
                child = dict(pid=axes.child.pid, returncode=axes.child.returncode,
                             exited=not Path('/proc', str(axes.child.pid)).exists())
                children.append(child)
                assert child['exited'] and child['returncode'] == 0
except BaseException:
    failure = traceback.format_exc()
finally:
    node.destroy_node()
    rclpy.shutdown()
    result = dict(passed=failure is None, failure=failure, cases=results, children=children,
                  domain=209, hardware_admission=False,
                  binary=dict(path=str(binary), sha256=hashlib.sha256(binary.read_bytes()).hexdigest()),
                  test=dict(path=__file__, sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()),
                  scope='Real controller lifecycle with independent scripted state/fast streams; no CAN or physical performance evidence')
    (directory / 'RESULT.json').write_text(json.dumps(result, indent=2) + '\n')
if failure:
    raise RuntimeError(failure)
print(json.dumps(dict(passed=True, cases=len(results), children_exited=len(children))))
