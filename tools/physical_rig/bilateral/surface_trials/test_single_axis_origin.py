"""No ROS or hardware: exercise the existing finite disabled-wait boundary."""
from types import SimpleNamespace

import pytest

from single_axis_origin import origin_ready, wait_for_origin, wait_for_initial_state


def feedback(**changes):
    values = dict(motor_id=2, feedback_count=17, receive_time=10.099,
                  position=-334.15, velocity=0., torque=0., absolute_position_valid=True)
    values.update(changes)
    return SimpleNamespace(**values)


def test_probe_expiry_and_own_recent_feedback_are_both_required():
    assert not origin_ready(feedback(receive_time=10.089), 2, 10.09, 10.)
    assert not origin_ready(None, 2, 10.101, 10.)
    assert origin_ready(feedback(), 2, 10.101, 10.)
    assert not origin_ready(feedback(receive_time=10.), 2, 10.101, 10.)
    assert not origin_ready(feedback(receive_time=10.07), 2, 10.101, 10.)
    assert not origin_ready(feedback(receive_time=10.102), 2, 10.101, 10.)


@pytest.mark.parametrize('changes', [dict(motor_id=1), dict(absolute_position_valid=False),
    dict(position=float('nan')), dict(velocity=float('inf')), dict(torque=float('-inf')),
    dict(receive_time=float('nan'))])
def test_invalid_origin_never_becomes_ready(changes):
    assert not origin_ready(feedback(**changes), 2, 10.101, 10.)


def test_delayed_selected_feedback_uses_the_same_wait_budget():
    clock = [10.]
    rig = SimpleNamespace(axis=2, axis_feedback=None)
    calls = []

    def wait(predicate, timeout):
        calls.append(timeout)
        clock[0] = 10.101
        assert not predicate()  # Expiry alone was the old admission predicate.
        clock[0] = 10.15
        rig.axis_feedback = feedback(receive_time=10.149)
        assert predicate()

    rig.wait = wait
    result = {}
    wait_for_origin(rig, 10., result, lambda: clock[0])
    assert calls == [.2]
    assert result['origin_ready_wait']['ready']
    assert result['origin_ready_wait']['feedback']['receive_time'] == 10.149


def test_timeout_keeps_diagnostic_and_does_not_retry_or_reset_timer():
    clock = [10.]
    rig = SimpleNamespace(axis=2, axis_feedback=None)
    calls = []

    def wait(predicate, timeout):
        calls.append(timeout)
        clock[0] = 10.201
        assert not predicate()
        raise TimeoutError('original preparation deadline')

    rig.wait = wait
    result = {}
    with pytest.raises(TimeoutError, match='original preparation deadline'):
        wait_for_origin(rig, 10., result, lambda: clock[0])
    assert calls == [.2]
    assert result['origin_ready_wait']['feedback'] is None
    assert not result['origin_ready_wait']['ready']


def test_initial_discovery_waits_for_own_feedback_with_original_budget():
    clock = [10.]
    rig = SimpleNamespace(axis=2, axis_feedback=None, fresh=lambda: True,
                          bilateral=object(), bus=object())
    calls = []

    def wait(predicate, timeout):
        calls.append(timeout)
        clock[0] = 11.
        assert not predicate()  # Other topics alone do not admit preparation.
        rig.axis_feedback = feedback(receive_time=10.9)
        assert not predicate()  # Stale delivered feedback does not admit it.
        rig.axis_feedback = feedback(receive_time=10.999)
        assert predicate()
        rig.bus = None
        assert not predicate()
        rig.bus = object()

    rig.wait = wait
    result = {}
    wait_for_initial_state(rig, result, lambda: clock[0])
    assert calls == [10]
    assert result['initial_state_wait']['ready']


def test_initial_discovery_timeout_remains_failure_with_own_evidence():
    clock = [10.]
    rig = SimpleNamespace(axis=2, axis_feedback=None, fresh=lambda: True,
                          bilateral=object(), bus=object())
    calls = []

    def wait(predicate, timeout):
        calls.append(timeout)
        clock[0] = 20.
        assert not predicate()
        raise TimeoutError('initial discovery deadline')

    rig.wait = wait
    result = {}
    with pytest.raises(TimeoutError, match='initial discovery deadline'):
        wait_for_initial_state(rig, result, lambda: clock[0])
    assert calls == [10]
    assert result['initial_state_wait']['feedback'] is None
    assert not result['initial_state_wait']['ready']
