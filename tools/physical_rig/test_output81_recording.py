"""Output81 opt-in, source provenance and recording completeness; no ROS/hardware."""
from copy import deepcopy
import json
from pathlib import Path
import struct
import subprocess
import sys
import time
from types import ModuleType, SimpleNamespace

import pytest

from run_plan import Rig, recording_issues
from bilateral.record_only import Evidence, load_output_observation_type, output_observation_problem


def observation(received=99.99, observation_id=1):
    value = -305.25
    ns = round(received*1e9)
    return dict(axis=2, host_time=received+.001, topic='/motor_2/output_position_observation',
        state=1, valid=True, session_locked=False, device_sample_time_known=False,
        source_id='this', motor_id=2, task_id=0, observation_id=observation_id,
        observation_epoch=7, bus_epoch=11, profile='test', direction=1., software_offset=0.,
        mapping_p=12.5, mapping_v=50., mapping_t=10., register_address=81,
        sensor='output_encoder', output_position=value,
        raw_value=struct.unpack('<I', struct.pack('<f', value))[0],
        requested_steady=ns-2000000, tx_steady=ns-1000000, rx_steady=ns,
        completed_steady=ns+200000, missed_slots=0, completed_count=observation_id)


def preparation(monkeypatch):
    monkeypatch.setattr(time, 'monotonic', lambda: 100.)
    rig = Rig.__new__(Rig)
    rig.fresh = lambda: True
    rig.source = 'this'
    rig.bus = SimpleNamespace(epoch=11)
    target = dict(position=0., velocity=0., kp=0., kd=1.305, torque=0.)
    axes = {2: [target]}
    rig.states = {2: SimpleNamespace(phase=2, status=1, active_source='this',
        applied_target_sequence=12, output_inhibited=False, velocity=0.,
        direction=1., software_offset=0., pmax=12.5, vmax=50., tmax=10.,
        active_target=SimpleNamespace(**target))}
    rig.first_target_ack = {2: 10}
    rig.wire_targets = {2: (99.99, tuple(target[k] for k in ('position', 'velocity', 'kp', 'kd', 'torque')))}
    rig.observations = {2: SimpleNamespace(valid=True, source_id='this',
        native_position=-305.25, tx_steady=99989000000, rx_steady=99990000000)}
    rig.output_observations = {2: SimpleNamespace(**observation())}
    return rig, axes, 99.95


def test_default_old_environment_never_imports_new_output_type(monkeypatch):
    import builtins
    original = builtins.__import__
    def blocked(name, *args, **kwargs):
        if name.startswith('dm_motor_interfaces'):
            raise AssertionError('optional message imported without opt-in')
        return original(name, *args, **kwargs)
    monkeypatch.setattr(builtins, '__import__', blocked)
    assert load_output_observation_type(False) is None


def test_missing_new_type_fails_before_ros_initialization(monkeypatch, tmp_path):
    package, message = ModuleType('dm_motor_interfaces'), ModuleType('dm_motor_interfaces.msg')
    package.__path__ = []
    message.MotorPositionObservation = object  # Existing native80 environment.
    monkeypatch.setitem(sys.modules, 'dm_motor_interfaces', package)
    monkeypatch.setitem(sys.modules, 'dm_motor_interfaces.msg', message)
    called = []
    monkeypatch.setitem(sys.modules, 'rclpy', SimpleNamespace(init=lambda: called.append('init')))
    with pytest.raises(RuntimeError, match='MotorOutputPositionObservation'):
        Rig(tmp_path, output_required=True)
    assert called == []


def test_output81_is_explicit_and_never_substitutes_for_native80(monkeypatch):
    rig, axes, fence = preparation(monkeypatch)
    assert rig.prepared(axes, fence, True)
    assert rig.prepared(axes, fence, False, True)
    rig.observations[2] = rig.output_observations[2]
    assert not rig.prepared(axes, fence, True)
    assert rig.prepared(axes, fence, False, True)
    assert not rig.prepared(axes, fence, True, True)
    assert not rig.prepared({1: axes[2]}, fence, False, True)


@pytest.mark.parametrize('field,value', [
    ('register_address', 80), ('sensor', 'motor'), ('source_id', 'other'),
    ('motor_id', 1), ('state', 2), ('valid', False), ('device_sample_time_known', True),
    ('output_position', -305.0), ('raw_value', 0), ('observation_epoch', 0),
    ('bus_epoch', 0), ('bus_epoch', 12), ('session_locked', True), ('source_id', ''),
    ('completed_count', 0), ('completed_count', 1.5), ('missed_slots', -1),
    ('direction', -1.), ('software_offset', .1), ('mapping_p', 10.),
    ('requested_steady', 99995000000), ('rx_steady', 100100000000),
])
def test_preparation_rejects_wrong_identity_value_clock_or_mapping(monkeypatch, field, value):
    rig, axes, fence = preparation(monkeypatch)
    setattr(rig.output_observations[2], field, value)
    assert not rig.prepared(axes, fence, False, True)


def test_output_freshness_and_existing_motor_application_guards_remain(monkeypatch):
    rig, axes, fence = preparation(monkeypatch)
    rig.output_observations[2] = SimpleNamespace(**observation(99.8))
    assert not rig.prepared(axes, fence, False, True)
    rig.output_observations[2] = SimpleNamespace(**observation())
    rig.first_target_ack.clear()
    assert not rig.prepared(axes, fence, False, True)
    rig.first_target_ack[2] = 10
    rig.states[2].applied_target_sequence = 0
    assert not rig.prepared(axes, fence, False, True)


def recording(rows=None):
    evidence = Evidence()
    if rows is None:
        rows = [observation(9.96+i*.008, i+1) for i in range(133)]
    for row in rows:
        evidence.record('output_observations', row)
    span = dict(first=9., last=12.)
    report = dict(success=True, qualified=True, quality_issues=[],
        feedback_evidence={str(a): {'receive_time': {'steady': dict(span)}} for a in (1, 2, 3)},
        streams={f'state:{a}:/motor_{a}/state': dict(span) for a in (1, 2, 3)},
        clock_evidence={f'wire:all:{d}:received_steady': dict(first=9e9, last=12e9) for d in ('RX', 'TX')},
        state_evidence={'2': {'identities': [dict(motor_id=2, direction=1., software_offset=0., pmax=12.5, vmax=50., tmax=10.)]}},
        bus_evidence={'epoch': dict(first=11, last=11, minimum=11, maximum=11)},
        source_evidence={'2:this': {'sequence': {'producer': dict(first=1, last=510, count=510)}}},
        output_observation_axes=[2], output_position_evidence=evidence.output_observations)
    producer = {'axes': {'2': dict(arm_commands=10, plan_commands=500)}}
    return report, producer


def issues(report, producer):
    return recording_issues(report, producer, [2], 'this', 10., 1., output_required=True)


def test_output_records_separate_identity_raw_timing_cadence_and_source():
    report, producer = recording()
    assert issues(report, producer) == []
    output = report['output_position_evidence']['2:this']
    assert output['identities'][0]['register_address'] == 81
    assert output['valid_rows'] == 133
    assert output['mean_rx_interval_s'] == pytest.approx(.008)
    assert output['max_rx_gap_s'] == pytest.approx(.008)
    assert output['cumulative_counters']['completed_count']['last'] == 133
    report['output_position_evidence']['2:other'] = report['output_position_evidence'].pop('2:this')
    assert any('RX coverage' in x for x in issues(report, producer))


def test_missing_optional_output_does_not_break_native80_recordings():
    report, producer = recording()
    report.pop('output_position_evidence')
    report.pop('output_observation_axes')
    assert recording_issues(report, producer, [2], 'this', 10., 1.) == []
    assert issues(report, producer)


def test_invalid_samples_cannot_fill_interior_gaps_and_raw_failures_stay_visible():
    rows = [observation(9.96+i*.008, i+1) for i in range(133)]
    for i in (50, 51):
        rows[i]['state'], rows[i]['valid'] = 2, False
    for i, row in enumerate(rows):
        row['completed_count'] -= int(i >= 50) + int(i >= 51)
    report, producer = recording(rows)
    output = report['output_position_evidence']['2:this']
    assert output['invalid_rows'] == 2
    assert output['observation_id']['value']['missing'] == 0
    assert output['completed_sequence']['value']['missing'] == 0
    assert output['max_rx_gap_s'] == pytest.approx(.024)
    assert any('20ms' in x for x in issues(report, producer))


def test_missing_complete_record_is_rejected_even_with_a_short_16ms_gap():
    rows = [observation(9.96+i*.008, i+1) for i in range(133) if i != 50]
    report, producer = recording(rows)
    assert report['output_position_evidence']['2:this']['max_rx_gap_s'] == pytest.approx(.016)
    assert any('missing completion record' in x for x in issues(report, producer))


def test_busy_attempt_id_gap_is_not_mistaken_for_a_missing_completion():
    rows = [observation(9.96+i*.008, i+1) for i in range(133)]
    for row in rows[50:]:
        row['observation_id'] += 1
        row['missed_slots'] += 1
    report, producer = recording(rows)
    output = report['output_position_evidence']['2:this']
    assert output['observation_id']['value']['missing'] == 1
    assert output['completed_sequence']['value']['missing'] == 0
    assert issues(report, producer) == []


def test_one_recorded_failed_slot_does_not_increment_the_complete_counter():
    rows = [observation(9.96+i*.008, i+1) for i in range(133)]
    rows[50]['state'], rows[50]['valid'] = 2, False
    for row in rows[50:]:
        row['completed_count'] -= 1
        row['missed_slots'] += 1
    report, producer = recording(rows)
    output = report['output_position_evidence']['2:this']
    assert output['invalid_rows'] == 1
    assert output['completed_sequence']['value']['missing'] == 0
    assert output['max_rx_gap_s'] == pytest.approx(.016)
    assert issues(report, producer) == []


@pytest.mark.parametrize('change', ['raw', 'epoch', 'mapping', 'replay'])
def test_malformed_identity_raw_value_and_replay_cannot_qualify(change):
    rows = [observation(9.96+i*.008, i+1) for i in range(133)]
    if change == 'raw':
        rows[50]['output_position'] += .01
    elif change == 'epoch':
        rows[50]['observation_epoch'] += 1
    elif change == 'mapping':
        for row in rows:
            row['mapping_p'] = 10.
    else:
        rows.insert(51, deepcopy(rows[50]))
    report, producer = recording(rows)
    assert issues(report, producer)


def test_output_cli_is_b_only_and_mutually_exclusive_without_ros(tmp_path):
    plan = tmp_path/'a.csv'
    plan.write_text('time,axis,position,velocity,kp,kd,torque\n0,1,0,0,0,1,0\n1,1,0,0,0,0,0\n')
    script = Path(__file__).with_name('run_plan.py')
    base = [sys.executable, '-S', str(script), '--plan', str(plan), '--stream-binary', '/unused', '--output', str(tmp_path/'new')]
    wrong_axis = subprocess.run(base+['--require-output81'], text=True, capture_output=True)
    assert wrong_axis.returncode == 2 and 'sole planned axis' in wrong_axis.stderr
    both = subprocess.run(base+['--require-output81', '--require-native80'], text=True, capture_output=True)
    assert both.returncode == 2 and 'not allowed' in both.stderr
    default = subprocess.run(base, text=True, capture_output=True)
    assert default.returncode == 0 and json.loads(default.stdout)['axes'] == [1]
