"""Production controller with scripted feedback; no motor, plant or CAN transport.

Position and compact velocity are deliberately independent to isolate the host
spring from velocity damping. This is a wiring regression, not a physical test.
"""
import csv
import json
import os
from pathlib import Path
import time

import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from dm_motor_interfaces.msg import BilateralState, MotorRequest, MotorSetpoint
from std_srvs.srv import Trigger

from bilateral_fixture import FakeAxes, configure_test_environment


@pytest.fixture
def node(tmp_path):
    configure_test_environment(tmp_path)
    rclpy.init()
    probe = Node('synchronized_spring_probe', enable_rosout=False, start_parameter_services=False)
    try:
        yield probe
    finally:
        probe.destroy_node()
        rclpy.shutdown()


def binary():
    value = os.environ.get('DM_BILATERAL_TEST_NODE')
    assert value and Path(value).is_file(), 'Set the production candidate executable explicitly'
    return str(Path(value).resolve())


def ready(axes):
    axes.wait(lambda: axes.states and axes.state.commands_ready and axes.state.paired
              and axes.start_client.service_is_ready())
    axes.hold(.08)
    axes.start()


def test_spring_response_keeps_k200_dc_and_resets_after_stop(node, tmp_path):
    positions = [0., 0.]

    def feedback(axis, message):
        message.position = positions[axis]
        message.velocity = 0.
        return message

    axes = FakeAxes(node, tmp_path / 'spring_response', binary(), overrides={
        'control_mode': 'differential_torque', 'stiffness': '200.0',
        'coupling_damping': '0.65', 'friction_compensation_enabled': 'false',
        'spring_high_frequency_ratio': '0.375', 'spring_transition_time': '0.04'},
        feedback_transform=feedback, kd_limit=5.)
    try:
        ready(axes)
        axes.hold(.1)
        changed = time.monotonic()
        positions[0] = .01
        axes.hold(.5)
        assert axes.state.phase == BilateralState.ACTIVE and not axes.state.output_inhibited
        assert 'spring DC gain=1' in axes.state.message
        for axis in (0, 1):
            transient = [abs(c.torque) for t, a, c in axes.full_targets
                         if a == axis and changed + .008 < t < changed + .025]
            steady = [abs(c.torque) for t, a, c in axes.full_targets
                      if a == axis and changed + .35 < t < changed + .48]
            assert transient and .65 < min(transient) < 1.5
            assert steady and all(1.95 < x < 2.05 for x in steady)
        response = axes.call(axes.stop_client, Trigger.Request())
        assert response.success
        axes.wait(lambda: axes.state.stop_confirmed)
        ready(axes)
        restarted = time.monotonic()
        axes.hold(.15)
        assert abs(axes.state.position_error) < 1e-10
        assert all(abs(c.torque) < .05 for t, _, c in axes.full_targets
                   if t > restarted + .05)
        response = axes.call(axes.stop_client, Trigger.Request())
        assert response.success
        axes.wait(lambda: axes.state.stop_confirmed)
    finally:
        axes.close()


@pytest.mark.parametrize('capacity', [10000, 8])
def test_optional_timing_trace_matches_consumed_feedback_and_does_not_limit_motion(node, tmp_path, capacity):
    def feedback(axis, message):
        if axis == 0:
            message.receive_time -= .004
        return message

    trace = tmp_path / 'timing.csv'
    axes = FakeAxes(node, tmp_path / 'timing', binary(), overrides={
        'control_mode': 'differential_torque', 'friction_compensation_enabled': 'false',
        'timing_trace_file': str(trace), 'timing_trace_capacity': str(capacity)},
        feedback_transform=feedback)
    targets = set()
    target_qos = QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT)
    subscriptions = [node.create_subscription(MotorSetpoint, axis+'/setpoint',
                     lambda message, i=i: targets.add((i, message.sequence)), target_qos)
                     for i, axis in enumerate(axes.axes)]
    try:
        ready(axes)
        initial = axes.state.command_count
        axes.hold(.2)
        assert axes.state.phase == BilateralState.ACTIVE and not axes.state.output_inhibited
        assert axes.state.command_count > initial + 30
        assert trace.read_bytes() == b''
        response = axes.call(axes.stop_client, Trigger.Request())
        assert response.success
        axes.wait(lambda: axes.state.stop_confirmed)
    finally:
        axes.close()
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
    lines = trace.read_text().splitlines()
    records = list(csv.DictReader(line for line in lines if not line.startswith('#')))
    if capacity == 8:
        assert len(records) == 8 and 'dropped=0 ' not in lines[-1]
        return
    assert 'dropped=0 ' in lines[-1]
    accepted = {}
    controls = 0
    for row in records:
        kind = int(row['kind'])
        if kind in (1, 2):
            axis = kind-1
            suffix = 'a' if axis == 0 else 'b'
            timestamp = float(row[f'feedback_time_{suffix}'])
            arrival = float(row['host_time'])
            assert arrival-timestamp >= (.0049 if axis == 0 else .0009)
            accepted[axis, int(row[f'feedback_sequence_{suffix}'])] = arrival
        else:
            assert kind == 3
            controls += 1
            for axis, suffix in enumerate(('a', 'b')):
                key = axis, int(row[f'feedback_sequence_{suffix}'])
                assert accepted[key] <= float(row['control_time']) <= float(row['host_time'])
                assert float(row['common_time']) <= float(row[f'feedback_time_{suffix}'])
                assert (axis, int(row[f'target_sequence_{suffix}'])) in targets
    assert controls >= 50


def test_differential_start_and_motion_accept_continuous_multiturn_positions(node, tmp_path):
    positions = [130., -128.]

    def feedback(axis, message):
        message.position = positions[axis]
        return message

    axes = FakeAxes(node, tmp_path / 'multiturn', binary(),
                    overrides={'control_mode': 'differential_torque',
                               'friction_compensation_enabled': 'false'},
                    feedback_transform=feedback)
    try:
        ready(axes)
        assert axes.state.origin_a == positions[0]
        assert axes.state.origin_b == positions[1]
        for _ in range(50):
            positions[0] += .01
            positions[1] += .01
            axes.hold(.004)
        assert axes.state.phase == BilateralState.ACTIVE and not axes.state.output_inhibited, axes.describe()
        assert axes.full_targets
        assert all(target.kp == 0 and abs(target.position) <= 12.5
                   for _, _, target in axes.full_targets)
        assert abs(axes.state.position_error) < .02
        response = axes.call(axes.stop_client, Trigger.Request())
        assert response.success
        axes.wait(lambda: axes.state.stop_confirmed)
    finally:
        axes.close()


def test_common_motion_with_eight_ms_axis_delay_has_no_spurious_spring(node, tmp_path):
    movement_start = None
    drop_a = False
    samples = []

    def feedback(axis, message):
        if axis == 0:
            message.receive_time -= .008
            if drop_a:
                return None
        message.position = 0. if movement_start is None else 13.2 * max(0., message.receive_time - movement_start)
        # Isolate host spring: zero compact velocity, no friction assistance.
        message.velocity = 0.
        samples.append((time.monotonic(), axis, message.receive_time, message.position))
        return message

    axes = FakeAxes(node, tmp_path / 'skew', binary(),
                    overrides={'control_mode': 'differential_torque',
                               'friction_compensation_enabled': 'false'},
                    feedback_transform=feedback)
    try:
        ready(axes)
        movement_start = time.monotonic()
        axes.hold(.20)
        assert axes.state.phase == BilateralState.ACTIVE, axes.describe()
        observed = [(t, a, target.torque) for t, a, target in axes.full_targets
                    if movement_start + .05 < t < movement_start + .19]
        assert len(observed) >= 20
        # Old latest-sample subtraction produces about K*v*8ms = 5.28 Nm.
        # Tolerance includes native velocity quantization compensation.
        assert max(abs(torque) for _, _, torque in observed) < .05, observed
        drop_a = True
        stale_since = time.monotonic()
        request_marker = len(axes.requests)
        axes.hold(.12)
        assert axes.state.phase == BilateralState.ACTIVE and axes.state.output_inhibited, axes.describe()
        stale_targets = [target for t, _, target in axes.full_targets if t > stale_since + .04]
        assert all(target.kp == 0 and target.kd == 0 and abs(target.torque) < .01
                   for target in stale_targets), stale_targets
        drop_a = False
        axes.wait(lambda: axes.source == ['', ''])
        assert axes.enabled == [True, True]
        assert (MotorRequest.OPERATION, MotorRequest.DISABLE) not in axes.requests[request_marker:]
        assert axes.call(axes.stop_client, Trigger.Request()).success
        axes.wait(lambda: axes.state.stop_confirmed)
        assert axes.state.phase in (BilateralState.IDLE, BilateralState.FAULT)
        (tmp_path / 'synchronization-evidence.json').write_text(json.dumps({
            'scripted_feedback_only': True, 'speed': 13.2, 'axis_a_age_offset': .008,
            'samples': samples, 'checked_targets': observed, 'stale_since': stale_since,
            'final_phase': axes.state.phase}, indent=2))
    finally:
        axes.close()


def test_explicit_viscosity_reaches_only_selected_axis_without_changing_model_domain(node, tmp_path):
    moving = False

    def feedback(axis, message):
        message.velocity = 5. if moving else 0.
        return message

    axes = FakeAxes(node, tmp_path / 'viscosity', binary(),
                    overrides={'control_mode': 'differential_torque',
                               'extra_viscous_a': 0., 'extra_viscous_b': .02,
                               'extra_viscous_velocity_limit': 13.2,
                               'friction_torque_limit': .4}, feedback_transform=feedback)
    try:
        ready(axes)
        moving = True
        axes.hold(.20)
        state = axes.state
        assert state.phase == BilateralState.ACTIVE, axes.describe()
        assert state.friction_torque_a == pytest.approx(.06, abs=.0001)
        # MIT input is bin-centered by the production node before the shared filter.
        assert state.friction_torque_b == pytest.approx(.1602442, abs=.0001)
        assert state.compensation_velocity_max_b == 1.
        assert state.compensation_clamped_b
        assert 'separate from calibration' in state.compensation_message_b
        moving = False
        axes.hold(.04)
        assert axes.state.friction_torque_a == axes.state.friction_torque_b == 0.
        reply = axes.call(axes.stop_client, Trigger.Request())
        assert reply.success
        axes.wait(lambda: axes.state.stop_confirmed)
    finally:
        axes.close()
