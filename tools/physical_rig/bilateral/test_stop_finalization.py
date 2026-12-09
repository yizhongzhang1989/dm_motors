"""Fresh post-request proof and independent guard lifecycle; no physical CAN."""
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('finalization_trial', HERE / 'run_trial.py')
trial = importlib.util.module_from_spec(spec)
spec.loader.exec_module(trial)


def test_two_senders_allow_the_controller_stop_lifecycle_to_finish():
    needed = trial.controller_withdrawal_needed
    for mode in ('stop', 'neutral'):
        assert needed(mode, 0, True, True, True, False)  # Each sender submits once.
        assert needed(mode, 0, True, True, False, True)  # A stale status is insufficient.
    assert not needed('stop', 4, False, False, True, True)
    assert not needed('stop', 0, True, False, True, True)
    assert not needed('stop', 5, True, False, True, True)
    assert needed('stop', 3, False, False, True, True)
    assert needed('stop', 5, False, False, True, True)
    assert not needed('neutral', 3, False, True, True, True)
    assert needed('neutral', 3, False, False, True, True)


def test_trial_fraction_is_explicit_bounded_and_only_for_enabled_assistance():
    settings = trial.condition_settings('bilateral_friction', friction_fraction=.3)
    assert settings['friction_compensation_enabled']
    assert settings['friction_compensation_fraction'] == .3
    assert 'friction_compensation_fraction' not in trial.condition_settings('bilateral_friction')
    for bad in (-.01, 1.01, float('nan'), float('inf'), True):
        with pytest.raises(ValueError, match='friction-fraction'):
            trial.condition_settings('bilateral_friction', friction_fraction=bad)
    for condition in ('passive', 'bilateral_no_friction'):
        with pytest.raises(ValueError, match='friction-enabled'):
            trial.condition_settings(condition, friction_fraction=.3)


def test_restoration_requires_all_three_stopped_observations_after_last_request():
    states = {a: SimpleNamespace(phase=0, status=0, active_source='', target_active=False,
                                 task_active=False, feedback_receive_time=10.01) for a in (1, 2, 3)}
    feedback = {a: SimpleNamespace(receive_time=10.01) for a in (1, 2, 3)}
    bilateral = SimpleNamespace(phase=0, stop_confirmed=True)
    def ready(arrival=10.01):
        return trial.stopped_after_fence(states, feedback, bilateral, arrival, 10., 10.015)
    assert ready()
    assert not ready(9.999)
    for value in (9.999, 10., 10.016):
        feedback[3].receive_time = value
        assert not ready()
    feedback[3].receive_time = 10.01
    for attribute, bad in [('phase', 2), ('status', 1), ('active_source', 'another'),
                           ('target_active', True), ('task_active', True), ('feedback_receive_time', 9.999)]:
        old = getattr(states[3], attribute)
        setattr(states[3], attribute, bad)
        assert not ready()
        setattr(states[3], attribute, old)
    bilateral.phase = 4
    assert not ready()
    bilateral.phase = 0
    assert ready()


@pytest.mark.parametrize('stop_duration', [.06, .6])
def test_guard_does_not_restart_stop_after_confirming_it(tmp_path, stop_duration):
    if os.environ.get('DM_RIG_GUARD_ROS_TEST') != '1':
        pytest.skip('Set DM_RIG_GUARD_ROS_TEST=1 in a private ROS domain')
    assert 1 <= int(os.environ.get('ROS_DOMAIN_ID', '0')) <= 232
    assert os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE')
    import rclpy
    from dm_motor_interfaces.msg import MotorState, MotorFeedback, MotorRequest, BilateralState
    from dm_motor_interfaces.srv import BilateralControl

    rclpy.init()
    node = rclpy.create_node('isolated_guard_stop_fixture')
    state_pub = {a: node.create_publisher(MotorState, f'/motor_{a}/state', 64) for a in (1, 2, 3)}
    feedback_pub = {a: node.create_publisher(MotorFeedback, f'/motor_{a}/feedback', 64) for a in (1, 2, 3)}
    bilateral_pub = node.create_publisher(BilateralState, '/bilateral_control/state', 64)
    stop_calls, commands = [], []
    def control(request, response):
        assert request.operation == BilateralControl.Request.STOP
        stop_calls.append(time.monotonic())
        response.success = True
        response.message = 'STOP accepted; wait for fresh IDLE'
        return response
    service = node.create_service(BilateralControl, '/bilateral_control/operator_control', control)
    subscriptions = [node.create_subscription(MotorRequest, f'/motor_{a}/control', commands.append, 64)
                     for a in (1, 2, 3)]
    config = dict(schema=2, axes=[dict(namespace=f'/motor_{a}', motor_id=a, origin=0., sources=['fixture'])
                                for a in (1, 2, 3)], bilateral_namespace='/bilateral_control',
                  session='fixture-session', motion_duration_s=.1, max_total_duration_s=12.,
                  result_path=str(tmp_path/'result.json'))
    path = tmp_path/'config.json'
    path.write_text(json.dumps(config))
    process = None
    events, buffer, sequence, count = [], bytearray(), 0, 0
    last_publish = 0.
    def pump():
        nonlocal last_publish, count
        now = time.monotonic()
        if now-last_publish >= .002:
            count += 1
            for a in (1, 2, 3):
                state = MotorState(motor_id=a, ready=True, phase=0, status=0,
                                   feedback_receive_time=now, feedback_age=0.)
                feedback = MotorFeedback(motor_id=a, receive_time=now, feedback_count=count)
                state_pub[a].publish(state)
                feedback_pub[a].publish(feedback)
            # Every STOP restarts a finite confirmation lifecycle, like production.
            pending_stop = bool(stop_calls and now-stop_calls[-1] < stop_duration)
            bilateral_pub.publish(BilateralState(phase=4 if pending_stop else 0,
                                                  stop_confirmed=not pending_stop))
            last_publish = now
        rclpy.spin_once(node, timeout_sec=.0005)
        if process is not None:
            try:
                buffer.extend(os.read(process.stdout.fileno(), 65536))
            except BlockingIOError:
                pass
            while b'\n' in buffer:
                line, _, rest = buffer.partition(b'\n')
                buffer[:] = rest
                events.append(json.loads(line))
    def until(predicate, seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic()<deadline:
            pump()
            if predicate():
                return
        raise AssertionError(f'Guard fixture timeout: {events}')
    def send(kind, **fields):
        nonlocal sequence
        sequence += 1
        process.stdin.write((json.dumps(dict(type=kind, seq=sequence, sent_time=time.monotonic(), **fields))+'\n').encode())
        process.stdin.flush()
    try:
        with (tmp_path/'guard.log').open('w') as error:
            process = subprocess.Popen([sys.executable, str(HERE/'stop_guard.py'), '--config', str(path), '--execute'],
                                       stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=error)
        os.set_blocking(process.stdout.fileno(), False)
        until(lambda: any(x['type']=='READY' for x in events), 5.)
        send('ARM')
        until(lambda: any(x['type']=='ARMED' for x in events), 2.)
        started = time.monotonic()
        send('RUNNING', started=started)
        until(lambda: time.monotonic()>=started+.11, .3)
        send('FINISH')
        until(lambda: process.poll() is not None, 6.)
        pump()
        assert process.returncode == 0, (tmp_path/'guard.log').read_text()
        result = json.loads((tmp_path/'result.json').read_text())
        assert result['success'] and result['stop_confirmed'] and result['stationary_observed'], result
        calls_at_completion = len(stop_calls)
        until(lambda: time.monotonic()>result['finished']+.3, .5)
        assert len(stop_calls) == calls_at_completion == 1
        assert stop_calls[-1] < result['finished']-stop_duration
        assert commands and all(x.operation == MotorRequest.DISABLE for x in commands)
    finally:
        if process is not None:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=3.)
            process.stdin.close()
            process.stdout.close()
        del subscriptions, service
        node.destroy_node()
        rclpy.shutdown()
