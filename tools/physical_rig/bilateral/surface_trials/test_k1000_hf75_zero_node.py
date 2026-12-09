"""Private ROS-domain fake-axis checks for the fixed HF75 diagnostic node."""
import importlib.util
import math
from pathlib import Path
import time

import pytest
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from dm_motor_interfaces.msg import BilateralState
from std_srvs.srv import Trigger

SUPPORT = Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/'
               'shelf-research-node-v1/source/test/private/test_ordinary_k20_research_node.DRAFT.py')
spec = importlib.util.spec_from_file_location('hf75_private_helpers', SUPPORT)
fx = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fx)
PROFILE = 'surface_k1000_hf75_zero_v1'
FIXED = dict(stiffness=1000., local_damping=.5, coupling_damping=.25,
             spring_high_frequency_ratio=.075, spring_transition_time=1.5)


def configuration(**changes):
    values = fx.selected_profile(research_profile=PROFILE,
                                 **{k: str(v) for k, v in FIXED.items()})
    values.update(changes)
    return values


@pytest.mark.parametrize('changes', [
    {'stiffness': '500.0'}, {'spring_high_frequency_ratio': '0.05'},
    {'spring_transition_time': '1.0'}, {'local_damping': '0.4'},
    {'coupling_damping': '0.3'}, {'direction': '-1'},
    {'friction_compensation_enabled': 'true'}, {'control_mode': 'shared_reference'},
    {'max_torque': '0.1'},
])
def test_invalid_fixed_profile_never_attaches_motors(tmp_path, changes):
    binary = fx.parent.private_environment(tmp_path)
    rclpy.init()
    node = Node('hf75_startup_reject', enable_rosout=False, start_parameter_services=False)
    axes = fx.old.ObservedAxes(node, tmp_path/'axes', binary, kd_limit=5.,
                               overrides=configuration(**changes))
    try:
        deadline = time.monotonic()+4.
        while axes.child.poll() is None and time.monotonic() < deadline:
            axes.pump(shutdown=True)
        assert axes.child.poll() == 1
        drain = time.monotonic()+.1
        while time.monotonic() < drain:
            axes.pump(shutdown=True)
        assert not axes.requests and not axes.observed_targets and not axes.full_targets
        assert axes.enabled == [False, False]
        log = (axes.directory/'controller.log').read_text()
        if changes == {'control_mode': 'shared_reference'}:
            # K1000 shared reference exceeds the native Kp range and is
            # rejected by Settings::validate before the profile check.
            assert 'Nonnegative gains required; mapped MIT Kp/Kd must respect the wire range' in log
        else:
            assert 'requires' in log
    finally:
        fx.parent.close_private(axes, node)


def test_fixed_transaction_step_restart_and_native_guard(tmp_path):
    binary = fx.parent.private_environment(tmp_path)
    rclpy.init()
    node = Node('hf75_fixed_diagnostic', enable_rosout=False, start_parameter_services=False)
    stimulus = fx.old.Stimulus()
    axes = fx.old.ObservedAxes(node, tmp_path/'axes', binary, kd_limit=5.,
                               feedback_transform=stimulus, overrides=configuration())
    atom = node.create_client(SetParametersAtomically, axes.namespace+'/controller/set_parameters_atomically')
    reader = node.create_client(GetParameters, axes.namespace+'/controller/get_parameters')

    def send(values):
        return axes.call(atom, SetParametersAtomically.Request(parameters=[
            Parameter(k, value=v).to_parameter_msg() for k, v in values.items()])).result

    def readback():
        values = axes.call(reader, GetParameters.Request(names=list(FIXED))).values
        return dict(zip(FIXED, [v.double_value for v in values]))

    try:
        axes.wait(lambda: axes.states and axes.state.commands_ready and axes.state.paired
                  and atom.service_is_ready() and reader.service_is_ready())
        axes.hold(.08)
        assert readback() == FIXED
        for values in ({'local_damping': .4, 'coupling_damping': .3},
                       {'stiffness': 500.}, {'spring_high_frequency_ratio': .1}):
            assert not send(values).successful
            assert readback() == FIXED
        axes.start()
        axes.hold(.2)
        assert PROFILE in axes.state.message and 'local_B=0.500000 coupling_D=0.250000' in axes.state.message
        assert not send({'local_damping': .5}).successful  # Active interlock even for no-op.
        stimulus.position = .001
        start = time.monotonic()
        axes.hold(.4)
        pairs = [(at-start, abs(fx.nominal_component(v.target_a)))
                 for at, v in axes.states if start+.01 < at < start+.39
                 and v.phase == BilateralState.ACTIVE]
        for low, high in ((.03, .10), (.25, .36)):
            points = [(dt, force) for dt, force in pairs if low < dt < high]
            assert points
            for dt, force in points:
                expected = .64*math.tanh(.001*(75.+925.*(1.-math.exp(-dt/1.5)))/.64)
                assert abs(force-expected) < .016, (dt, force, expected)
        assert all(t.kp == 0. and t.kd == 1. for t in (axes.state.target_a, axes.state.target_b))
        assert axes.call(axes.stop_client, Trigger.Request()).success
        axes.wait(lambda: axes.state.phase == BilateralState.IDLE and axes.state.stop_confirmed
                  and axes.enabled == [False, False])
        axes.hold(.1)
        axes.start()
        axes.hold(.2)
        assert axes.state.phase == BilateralState.ACTIVE
        assert abs(fx.nominal_component(axes.state.target_a)) < 1e-10
        assert abs(fx.nominal_component(axes.state.target_b)) < 1e-10
        stimulus.mode = 'trip'
        axes.wait(lambda: axes.state.phase == BilateralState.IDLE and axes.state.stop_confirmed,
                  timeout=4.)
        assert axes.enabled == [False, False]
        assert any('prepublication_native_estimate axis=2' in v.message for _, v in axes.states)
    finally:
        node.destroy_client(atom)
        node.destroy_client(reader)
        fx.parent.close_private(axes, node)


@pytest.mark.parametrize('profile,zero_start', [
    ('surface_k1000_hf75_v1', False), ('surface_k1000_hf75_zero_v1', True),
])
def test_first_enabled_half_bin_error_and_restart(tmp_path, profile, zero_start):
    binary = fx.parent.private_environment(tmp_path)
    rclpy.init()
    node = Node('hf75_startup_memory', enable_rosout=False, start_parameter_services=False)
    stimulus = fx.old.Stimulus()
    holder = []

    def feedback(axis, message):
        stimulus.position = -25./65535./2 if holder and all(holder[0].enabled) else 0.
        return stimulus(axis, message)

    axes = fx.old.ObservedAxes(node, tmp_path/'axes', binary, kd_limit=5.,
        feedback_transform=feedback, overrides=configuration(research_profile=profile))
    holder.append(axes)
    try:
        axes.wait(lambda: axes.states and axes.state.commands_ready and axes.state.paired)
        axes.hold(.08)
        for restart in range(2):
            before = time.monotonic()
            axes.start()
            axes.hold(.08)
            for axis in (1, 2):
                rows = [r for (a, seq), r in axes.by_sequence.items()
                        if a == axis and r['time'] >= before and r['values']['kd'] == 1.]
                assert rows
                target = rows[0]['values']
                _, (_, vd, _, kd, _) = fx.old.codec(target)
                spring = target['torque']-kd*(target['velocity']-vd)
                if zero_start:
                    assert abs(spring) < 1e-10
                else:
                    expected = .64*math.tanh((25./65535./2)*1000./.64)
                    assert abs(spring-(expected if axis == 1 else -expected)) < 1e-9
            assert axes.state.phase == BilateralState.ACTIVE
            assert axes.call(axes.stop_client, Trigger.Request()).success
            axes.wait(lambda: axes.state.phase == BilateralState.IDLE and axes.state.stop_confirmed
                      and axes.enabled == [False, False])
            axes.hold(.10)
    finally:
        fx.parent.close_private(axes, node)
