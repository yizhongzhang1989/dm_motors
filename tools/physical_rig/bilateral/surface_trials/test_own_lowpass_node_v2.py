"""Private ROS-domain tests for the fixed K20 low-pass candidate.

Fake feedback and real rebuilt node only. Full dispatch replay uses independent
analytic filters and literal MIT mapping; it is not a hardware qualification.
"""
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import time

import pytest
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from dm_motor_interfaces.msg import BilateralState, MotorRequest
from std_srvs.srv import Trigger

ROOT = Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop')
HELPER = ROOT/'shelf-research-node-v1/source/test/private/test_ordinary_k20_research_node.DRAFT.py'
spec = importlib.util.spec_from_file_location('own_lowpass_frozen_fixture', HELPER)
fx = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fx)
PROFILE = 'surface_k20_own_lowpass_damping_v1'
HALF_V = 50./4095.


def configuration(**changes):
    values = fx.selected_profile(research_profile=PROFILE, stiffness='20.0',
        local_damping='0.5', coupling_damping='0.25',
        spring_high_frequency_ratio='1.0', spring_transition_time='0.5')
    values.update(changes)
    return values


def stop(axes):
    before = time.monotonic()
    assert axes.call(axes.stop_client, Trigger.Request()).success
    axes.wait(lambda: axes.states[-1][0] > before and axes.state.phase == BilateralState.IDLE
        and axes.state.stop_confirmed and axes.enabled == [False, False])
    return before


@pytest.mark.parametrize('changes', [
    {'stiffness': '21.0'}, {'local_damping': '0.4'}, {'coupling_damping': '0.2'},
    {'nearest_feedforward': 'true'}, {'friction_compensation_enabled': 'true'},
    {'control_mode': 'shared_reference'}, {'max_torque': '0.1'},
    {'spring_high_frequency_ratio': '0.5'}, {'common_velocity_high_frequency_ratio': '0.5'},
])
def test_invalid_fixed_selector_has_no_attachment(tmp_path, changes):
    binary = fx.parent.private_environment(tmp_path)
    rclpy.init()
    node = Node('own_lowpass_invalid', enable_rosout=False, start_parameter_services=False)
    axes = fx.old.ObservedAxes(node, tmp_path/'axes', binary, kd_limit=5.,
        overrides=configuration(**changes))
    try:
        deadline = time.monotonic()+4
        while axes.child.poll() is None and time.monotonic() < deadline:
            axes.pump(shutdown=True)
        assert axes.child.poll() == 1
        deadline = time.monotonic()+.1
        while time.monotonic() < deadline:
            axes.pump(shutdown=True)
        assert not axes.requests and not axes.observed_targets and not axes.full_targets
        assert axes.enabled == [False, False]
    finally:
        fx.parent.close_private(axes, node)


def test_fixed_transaction_and_active_interlock(tmp_path):
    binary = fx.parent.private_environment(tmp_path)
    rclpy.init()
    node = Node('own_lowpass_transaction', enable_rosout=False, start_parameter_services=False)
    stimulus = fx.old.Stimulus()
    axes = fx.old.ObservedAxes(node, tmp_path/'axes', binary, kd_limit=5.,
        feedback_transform=stimulus, overrides=configuration())
    atom = node.create_client(SetParametersAtomically, axes.namespace+'/controller/set_parameters_atomically')
    read = node.create_client(GetParameters, axes.namespace+'/controller/get_parameters')
    original = dict(stiffness=20., local_damping=.5, coupling_damping=.25,
        spring_high_frequency_ratio=1., spring_transition_time=.5)
    def send(values):
        return axes.call(atom, SetParametersAtomically.Request(parameters=[
            Parameter(name, value=value).to_parameter_msg() for name, value in values.items()])).result
    def readback():
        values = axes.call(read, GetParameters.Request(names=list(original))).values
        return dict(zip(original, [value.double_value for value in values]))
    try:
        axes.wait(lambda: axes.states and axes.state.commands_ready and axes.state.paired
            and atom.service_is_ready() and read.service_is_ready())
        assert readback() == original
        assert send(original).successful
        for values in [dict(stiffness=21., local_damping=.5), dict(local_damping=.4),
                       dict(coupling_damping=.2), dict(stiffness=1000., spring_high_frequency_ratio=.05,
                            spring_transition_time=1.5)]:
            assert not send(values).successful
            assert readback() == original
        axes.start()
        axes.hold(.15)
        assert not send(original).successful
        assert readback() == original
        assert axes.state.phase == BilateralState.ACTIVE and axes.enabled == [True, True]
        assert 'research_profile='+PROFILE in axes.state.message
        assert 'own_velocity_lowpass_tau=0.030 local_reference_gain=-0.2' in axes.state.message
        assert all(t.kp == 0. and t.kd == .8 for t in (axes.state.target_a, axes.state.target_b))
        stop(axes)
        assert send(original).successful and readback() == original
    finally:
        node.destroy_client(atom)
        node.destroy_client(read)
        fx.parent.close_private(axes, node)


def save_replay_inputs(tmp_path, stimulus, axes, intervals):
    (tmp_path/'REPLAY-INPUTS.json').open('x').write(json.dumps(dict(
        sent=[dict(axis=k[0], sequence=k[1], sample=v) for k,v in stimulus.sent.items()],
        delivered=[dict(axis=k[0], sequence=k[1], sample=v) for k,v in axes.by_sequence.items()],
        intervals=intervals), indent=2)+'\n')


def replay(trace, stimulus, axes, intervals):
    """Reconstruct every emitted positive-gain pair, not only published states.

    Times and velocities come from the trace's latest-feedback sequence joins.
    Position interpolation comes from callback order. The expected low-pass,
    peer reference, direct K20 spring, brake, FF correction and raw native effort
    are evaluated separately from the C++ implementation.
    """
    history = [{}, {}]
    previous = [None, None]
    own, peer = [0., 0.], [0., 0.]
    spring_time, spring_error, episode = None, 0., None
    checked, duplicates, resets, neutral, raw_d655, recovering = 0, 0, 0, 0, 0, 0
    first_pairs, rows = [], []
    for row in fx.old.read_trace(trace):
        kind = int(row['kind'])
        if kind in (1, 2):
            suffix = 'a' if kind == 1 else 'b'
            sample = stimulus.sent[(kind, int(row['feedback_sequence_'+suffix]))]
            assert sample['time'] == float(row['feedback_time_'+suffix])
            history[kind-1][sample['time']] = sample['position']
            continue
        assert kind == 3
        when = float(row['host_time'])
        selection = next((i for i, item in enumerate(intervals) if item['start'] <= when < item['stop']), None)
        if selection is None:
            continue
        if selection != episode:
            episode = selection
            previous, own, peer = [None, None], [0., 0.], [0., 0.]
            spring_time, spring_error = None, 0.
            resets += 1
        common = float(row['common_time'])
        delivered = [axes.by_sequence[(i+1, int(row['target_sequence_'+s]))]
                     for i, s in enumerate(('a', 'b'))]
        if common < 0:
            assert all(item['values']['kd'] == 0. for item in delivered)
            previous, own, peer = [None, None], [0., 0.], [0., 0.]
            spring_time, spring_error = None, 0.
            neutral += 1
            continue
        assert int(row['phase']) == BilateralState.ACTIVE
        samples = [stimulus.sent[(i+1, int(row['feedback_sequence_'+s]))]
                   for i, s in enumerate(('a', 'b'))]
        velocity = [s['velocity']+HALF_V for s in samples]
        first = all(value is None for value in previous)
        for i, sample in enumerate(samples):
            assert sample['time'] == float(row['feedback_time_'+('a' if i == 0 else 'b')])
            if previous[i] is not None:
                dt = sample['time']-previous[i]
                assert 0 <= dt <= .020+1e-12
                if dt == 0:
                    duplicates += 1
                own[i] = velocity[i]+(own[i]-velocity[i])*math.exp(-dt/.030)
                peer[i] = velocity[i]+(peer[i]-velocity[i])*math.exp(-dt/.008)
            previous[i] = sample['time']
        reference_v = .25/.8*(peer[0]+peer[1])
        origin = intervals[episode]['origins']
        error = fx.old.at_time(history[0], common)-origin[0] - (
            fx.old.at_time(history[1], common)-origin[1])
        if spring_time is None:
            spring_time, spring_error = common, 0.
        elif common > spring_time:
            spring_time, spring_error = common, error
        else:
            assert common == spring_time
        spring = -.64*math.tanh(20.*spring_error/.64)
        vb, va = velocity[1], velocity[0]
        sign = 1 if vb > 0 else (-1 if vb < 0 else 0)
        brake = -sign*min(.1, .5*max(0., abs(vb)-max(0., sign*va)-2*HALF_V))
        scales = [item['values']['kd']/.8 for item in delivered]
        assert scales[0] == scales[1] and 0 < scales[0] <= 1.
        scale = scales[0]
        recovering += int(scale < 1.)
        for i, item in enumerate(delivered):
            target = item['values']
            assert item['enabled'] and item['source'] == intervals[episode]['source']
            assert target['kp'] == 0. and target['position'] == 0.
            assert abs(target['velocity']-reference_v) < 1e-12
            payload, (_, encoded_v, encoded_p, encoded_d, encoded_ff) = fx.old.codec(target)
            expected = scale*((spring if i == 0 else -spring)-.2*own[i]+(brake if i == 1 else 0.))
            expected += encoded_d*(reference_v-encoded_v)
            assert abs(target['torque']-expected) < 2e-12, (i, row, target, expected)
            raw = bytes.fromhex(payload)
            assert encoded_p == 0.
            if scale == 1.:
                assert ((raw[5]<<4)|(raw[6]>>4)) == 655
                raw_d655 += 1
            native = encoded_d*(encoded_v-samples[i]['velocity'])+encoded_ff
            assert abs(native) <= .8
            rows.append(dict(command=int(row['command_count']), axis=i+1,
                sequence=int(row['target_sequence_'+('a' if i == 0 else 'b')]),
                own=own[i], peer=peer[i], spring=spring, brake=brake, scale=scale,
                expected=expected, actual=target['torque'], payload=payload, native=native))
        if first:
            assert own == peer == [0., 0.] and spring_error == 0.
            first_pairs.append(dict(episode=episode, command=int(row['command_count']),
                own=own.copy(), peer=peer.copy(), spring=spring, brake=brake))
        checked += 1
    assert checked >= 50 and duplicates > 0 and raw_d655 >= 50
    return dict(pairs=checked, duplicate_inputs=duplicates, episodes=resets,
        neutral_pairs=neutral, recovering_pairs=recovering, raw_d655=raw_d655,
        first_pairs=first_pairs, targets=rows, trace_sha256=hashlib.sha256(trace.read_bytes()).hexdigest())


def test_complete_dispatch_replay_sign_steps_and_restart(tmp_path):
    binary = fx.parent.private_environment(tmp_path)
    rclpy.init()
    node = Node('own_lowpass_dispatch', enable_rosout=False, start_parameter_services=False)
    stimulus, speeds, holder = fx.old.Stimulus(), [0., 0.], []
    def feedback(axis, message):
        message = stimulus(axis, message)
        message.velocity = (speeds[axis] if holder and all(holder[0].enabled) else 0.)-HALF_V
        stimulus.sent[(axis+1, message.feedback_count)]['velocity'] = message.velocity
        return message
    trace = tmp_path/'timing.csv'
    axes = fx.old.ObservedAxes(node, tmp_path/'axes', binary, kd_limit=5., feedback_transform=feedback,
        overrides=configuration(timing_trace_file=str(trace), timing_trace_capacity='20000'))
    holder.append(axes)
    intervals = []
    try:
        axes.wait(lambda: axes.states and axes.state.commands_ready and axes.state.paired)
        for episode in range(2):
            # Disabled feedback is stationary for the original START gate.
            # Reapply nonzero own speed only after both enable confirmations;
            # the first control output must start with zero filter state.
            begin = time.monotonic()
            axes.start()
            origin = [axes.state.origin_a, axes.state.origin_b]
            source = axes.state.controller_source
            axes.hold(.08)
            cases = [(0., 0.), (.12, .12), (-.12, -.12), (.15, .10), (-.15, -.10),
                (0., 2*HALF_V), (0., -2*HALF_V), (0., 12*HALF_V),
                (0., -12*HALF_V), (-.05, .15), (.05, -.15), (0., .3), (0., -.3), (.16, .16)]
            for index, pair in enumerate(cases):
                speeds[:] = pair
                stimulus.position = (.001 if index % 2 else -.001)
                axes.hold(.045)
                assert axes.state.phase == BilateralState.ACTIVE and axes.state.recovery_scale == 1.
            end = stop(axes)
            intervals.append(dict(start=begin, stop=end, origins=origin, source=source))
            axes.hold(.06)
    finally:
        fx.parent.close_private(axes, node)
    save_replay_inputs(tmp_path, stimulus, axes, intervals)
    evidence = replay(trace, stimulus, axes, intervals)
    assert evidence['episodes'] == 2 and len(evidence['first_pairs']) == 2
    (tmp_path/'EVIDENCE.json').open('x').write(json.dumps(evidence, indent=2)+'\n')


def test_zero_gain_recovery_resets_filter(tmp_path):
    binary = fx.parent.private_environment(tmp_path)
    rclpy.init()
    node = Node('own_lowpass_recovery', enable_rosout=False, start_parameter_services=False)
    stimulus, holder = fx.old.Stimulus(), []
    def feedback(axis, message):
        message = stimulus(axis, message)
        message.velocity = (.15 if holder and all(holder[0].enabled) else 0.)-HALF_V
        stimulus.sent[(axis+1, message.feedback_count)]['velocity'] = message.velocity
        return message
    trace = tmp_path/'timing.csv'
    axes = fx.old.ObservedAxes(node, tmp_path/'axes', binary, kd_limit=5., feedback_transform=feedback,
        overrides=configuration(timing_trace_file=str(trace), timing_trace_capacity='20000'))
    holder.append(axes)
    try:
        axes.wait(lambda: axes.states and axes.state.commands_ready and axes.state.paired)
        begin = time.monotonic()
        axes.start()
        origin = [axes.state.origin_a, axes.state.origin_b]
        source = axes.state.controller_source
        axes.hold(.20)
        axes.feedback = False
        axes.hold(.035)
        axes.feedback = True
        axes.hold(.30)
        assert axes.state.phase == BilateralState.ACTIVE and axes.state.recovery_scale == 1.
        end = stop(axes)
    finally:
        fx.parent.close_private(axes, node)
    intervals = [dict(start=begin, stop=end, origins=origin, source=source)]
    save_replay_inputs(tmp_path, stimulus, axes, intervals)
    evidence = replay(trace, stimulus, axes, intervals)
    assert evidence['neutral_pairs'] > 0 and evidence['recovering_pairs'] > 0
    assert len(evidence['first_pairs']) == 2
    (tmp_path/'EVIDENCE.json').open('x').write(json.dumps(evidence, indent=2)+'\n')


@pytest.mark.parametrize('cause', ['native_torque', 'duplicate_changed_velocity', 'feedback_expiry'])
def test_invalid_feedback_withdraws_both_outputs(tmp_path, cause):
    binary = fx.parent.private_environment(tmp_path)
    rclpy.init()
    node = Node('own_lowpass_pair_guard', enable_rosout=False, start_parameter_services=False)
    stimulus, trigger = fx.old.Stimulus(), [False]
    saved_time, trip_sequence = [None], [None]
    def feedback(axis, message):
        message = stimulus(axis, message)
        if trigger[0]:
            if cause == 'native_torque' and axis == 1:
                message.velocity = 4.
            elif cause == 'duplicate_changed_velocity':
                message.receive_time = saved_time[0]
                message.velocity = .1-HALF_V
            if axis == 1 and trip_sequence[0] is None:
                trip_sequence[0] = message.feedback_count
        else:
            saved_time[0] = message.receive_time
        stimulus.sent[(axis+1, message.feedback_count)].update(time=message.receive_time, velocity=message.velocity)
        return message
    trace = tmp_path/'timing.csv'
    axes = fx.old.ObservedAxes(node, tmp_path/'axes', binary, kd_limit=5., feedback_transform=feedback,
        overrides=configuration(timing_trace_file=str(trace), timing_trace_capacity='20000'))
    evidence = {}
    try:
        fx.old.ready(axes)
        before = time.monotonic()
        trigger[0] = True
        if cause == 'feedback_expiry':
            axes.feedback = False
        if cause == 'native_torque':
            axes.wait(lambda: axes.state.phase == BilateralState.IDLE and axes.state.stop_confirmed
                and axes.enabled == [False, False])
        else:
            axes.wait(lambda: axes.state.output_inhibited and axes.state.recovery_scale == 0.)
            assert axes.enabled == [True, True]
            withdrawn = [r for r in axes.request_rows if r['time'] >= before and
                r['kind'] == MotorRequest.OPERATION and r['operation'] == MotorRequest.NEUTRAL]
            assert {r['axis'] for r in withdrawn} == {1, 2}
            evidence['withdrawn_before_explicit_stop'] = withdrawn
            stop(axes)
        messages = [v.message for _, v in axes.states]
        messages.append((axes.directory/'controller.log').read_text())
        required = {'native_torque': 'prepublication_native_estimate axis=2',
            'duplicate_changed_velocity': 'Lowpass reference has discontinuous feedback-receive time',
            'feedback_expiry': 'feedback/state missing or expired'}[cause]
        assert any(required in message for message in messages), messages
        requests = [r for r in axes.request_rows if r['time'] >= before]
        assert {r['axis'] for r in requests if r['kind'] == MotorRequest.OPERATION
            and r['operation'] == MotorRequest.DISABLE} == {1, 2}
        count = len(axes.by_sequence)
        axes.hold(.08)
        assert len(axes.by_sequence) == count
        evidence.update(cause=cause, required_message=required, requests=requests, stopped=True)
        if cause != 'feedback_expiry':
            evidence['rejected_B_sequence'] = trip_sequence[0]
    finally:
        fx.parent.close_private(axes, node)
    rows = fx.old.read_trace(trace)
    if cause != 'feedback_expiry':
        assert trip_sequence[0] is not None
        after = [r for r in rows if int(r['kind']) == 3 and int(r['feedback_sequence_b']) >= trip_sequence[0]]
        assert all(axes.by_sequence[(i+1, int(r['target_sequence_'+suffix]))]['values']['kd'] == 0.
            for r in after for i, suffix in enumerate(('a','b')))
        evidence['zero_gain_pairs_after_rejection'] = len(after)
    evidence['trace_sha256'] = hashlib.sha256(trace.read_bytes()).hexdigest()
    (tmp_path/'EVIDENCE.json').open('x').write(json.dumps(evidence, indent=2)+'\n')
