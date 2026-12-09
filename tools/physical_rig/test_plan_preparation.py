"""Start must prove motor application, even when a recorder sees every target."""
from copy import deepcopy
from types import SimpleNamespace
import time
import pytest

from run_plan import Rig, recording_issues


def test_read_only_deadline_cannot_send_after_discovery_or_logging_expiry(monkeypatch):
    now = [10.]
    monkeypatch.setattr(time, 'monotonic', lambda: now[0])
    sent = []
    endpoint = SimpleNamespace(is_ready=lambda: True, call_async=lambda req: sent.append(req))
    rig = Rig.__new__(Rig)
    rig.topics = {2: SimpleNamespace(endpoint=lambda name: endpoint)}
    rig.wait = lambda predicate, timeout: now.__setitem__(0, 12.)
    rig.event = lambda *args, **kwargs: None
    with pytest.raises(TimeoutError):
        rig.call(2, 'get_capabilities', object(), deadline=11.)
    assert sent == []
    now[0] = 10.
    rig.wait = lambda *args: None
    rig.event = lambda *args, **kwargs: now.__setitem__(0, 12.)
    with pytest.raises(TimeoutError):
        rig.call(2, 'get_capabilities', object(), deadline=11.)
    assert sent == []


def preparation():
    now = time.monotonic()
    rig = Rig.__new__(Rig)
    rig.fresh = lambda: True
    rig.source = 'this_experiment'
    rig.states, rig.first_target_ack, rig.wire_targets, rig.observations = {}, {}, {}, {}
    axes = {
        1: [dict(position=1., velocity=0., kp=150., kd=.8, torque=0.)],
        3: [dict(position=0., velocity=0., kp=0., kd=0., torque=0.)],
    }
    for axis, rows in axes.items():
        target = rows[0]
        rig.states[axis] = SimpleNamespace(phase=2, status=1, active_source=rig.source,
            applied_target_sequence=12, output_inhibited=False, velocity=0.,
            direction=1., software_offset=0., pmax=12.5, vmax=50., tmax=10.,
            active_target=SimpleNamespace(**target))
        rig.first_target_ack[axis] = 10
        rig.wire_targets[axis] = (now, tuple(target[key] for key in
                                           ('position', 'velocity', 'kp', 'kd', 'torque')))
        rig.observations[axis] = SimpleNamespace(valid=True, source_id=rig.source,
            tx_steady=int(now * 1e9), rx_steady=int(now * 1e9))
    return rig, axes, now - .1


def test_recorder_delivery_does_not_replace_a_driver_ack_and_applied_target():
    rig, axes, fence = preparation()
    assert rig.prepared(axes, fence, True)
    rig.first_target_ack.pop(1)
    assert not rig.prepared(axes, fence, True)
    rig.first_target_ack[1] = 10
    rig.states[1].applied_target_sequence = 0
    assert not rig.prepared(axes, fence, True)


def test_held_axis_must_actually_send_its_gain_on_the_wire_before_loading():
    rig, axes, fence = preparation()
    timestamp, _ = rig.wire_targets[1]
    rig.wire_targets[1] = (timestamp, (0., 0., 0., 0., 0.))
    assert not rig.prepared(axes, fence, True)


def test_native_observation_must_belong_to_this_source_and_after_preparation():
    rig, axes, fence = preparation()
    rig.observations[1].source_id = 'old_experiment'
    assert not rig.prepared(axes, fence, True)
    assert rig.prepared(axes, fence, False)
    rig.observations[1].source_id = rig.source
    rig.observations[1].tx_steady = int((fence - .01) * 1e9)
    assert not rig.prepared(axes, fence, True)


def test_disabled_inhibited_or_moving_axis_cannot_start_loading():
    rig, axes, fence = preparation()
    initial = deepcopy(rig.states[1])
    for field, value in (('phase', 0), ('status', 0), ('output_inhibited', True),
                         ('active_source', 'another_source'), ('velocity', 1.)):
        rig.states[1] = deepcopy(initial)
        setattr(rig.states[1], field, value)
        assert not rig.prepared(axes, fence, True)


def recording():
    span = dict(first=9., last=12.)
    report = dict(success=True, qualified=True, quality_issues=[],
        feedback_evidence={str(a): {'receive_time': {'steady': dict(span)}} for a in (1, 2, 3)},
        streams={f'state:{a}:/motor_{a}/state': dict(span) for a in (1, 2, 3)},
        clock_evidence={f'wire:all:{d}:received_steady': dict(first=9e9, last=12e9) for d in ('RX', 'TX')},
        source_evidence={'1:this': {'sequence': {'producer': dict(first=1, last=510, count=510)}}})
    producer = {'axes': {'1': dict(arm_commands=10, plan_commands=500)}}
    return report, producer


def test_late_recorder_is_rejected_even_when_its_observed_sequences_are_continuous():
    report, producer = recording()
    assert recording_issues(report, producer, [1], 'this', 10., 1.) == []
    report['source_evidence']['1:this']['sequence']['producer'] = dict(first=9, last=510, count=502)
    assert recording_issues(report, producer, [1], 'this', 10., 1.) == []  # Late ARM, complete GO.
    report['source_evidence']['1:this']['sequence']['producer'] = dict(first=501, last=510, count=10)
    assert 'every published target' in recording_issues(report, producer, [1], 'this', 10., 1.)[0]
    report, producer = recording()
    report['feedback_evidence']['2']['receive_time']['steady']['first'] = 10.1
    assert 'axis 2 feedback' in recording_issues(report, producer, [1], 'this', 10., 1.)[0]


def test_missing_recorder_and_truncated_wire_cannot_qualify_an_experiment():
    report, producer = recording()
    assert recording_issues({}, producer, [1], 'this', 10., 1.)
    report['clock_evidence']['wire:all:TX:received_steady']['last'] = 10.9e9
    assert 'CAN TX' in recording_issues(report, producer, [1], 'this', 10., 1.)[0]
