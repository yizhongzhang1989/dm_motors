"""Finite A-damped/C-onset diagnostic envelopes; no motor I/O."""
SOURCE = 'session287-AC-onset'
LEGACY_FIELDS = ('phase','controller_source','command_count','disturbance_id',
                 'angle_offset_id','disturbance_active','angle_offset_active','angle_offset_target')
POSITION_STEP = 25/65535
LIMITS = dict(active_AC_travel=.020, off_AC_travel=.20, B_travel=.005,
              speed=.5, torque=.8, fresh=.020, delivery=.008,
              enable_deadline=3.7, startup_deadline=.050,
              stop_fd=.020, stop_reply=.050)
CONTRACT = dict(maximum_rows=1792, step=.002, brake_minimum=.500,
                source_gap=.004, source_lateness=.001, source_valid_for=.030,
                native_register=81, disabled_tail=2.1, profile='historical_491_128')
OPPOSED_A_WITNESS = dict(axis=1, c_travel_reserve=.006)
OUTPUT_A_WITNESS = dict(axis=1, c_travel_reserve=.006, sensor='output81_motion')
JOINT_A_WITNESS = dict(axis=1, c_travel_reserve=.006, sensor='output81_joint_motion')


def validate_run_mode(config, recorder=False):
    import hashlib
    import json
    from pathlib import Path
    c=config
    assert c['contract']==CONTRACT and c['limits']==LIMITS
    assert 'source_cycle_phased' not in c, 'Rejected source drain schedule'
    if 'source_timing_trace' in c:
        assert c['virtual'] and c['source_timing_trace'] is True
    if 'source_serialized_frame' in c:
        assert c['virtual'] and c['source_serialized_frame'] is True
    if 'source_guard_heartbeat' in c:
        assert c['virtual'] and c['source_guard_heartbeat'] is True
    if 'source_acquisition_process' in c:
        assert c['virtual'] and c['source_acquisition_process'] is True
        assert c.get('source_guard_heartbeat') and c.get('source_serialized_frame') and c.get('bounded_stop_recovery')
    if 'bounded_stop_recovery' in c:
        assert c['virtual'] and c['bounded_stop_recovery'] is True
    if 'private_drop_initial_stop_fd' in c:
        assert c['virtual'] and c['private_drop_initial_stop_fd'] is True
        assert c.get('bounded_stop_recovery') and c['fault']=='startup_C'
    if 'private_drop_first_observed_stop_fd' in c:
        assert c['virtual'] and c['private_drop_first_observed_stop_fd'] is True
        assert c.get('source_acquisition_process') and c.get('bounded_stop_recovery') and c['fault']=='startup_C'
        assert 'private_drop_initial_stop_fd' not in c
    if 'onset_witness' in c:
        assert c['onset_witness'] in (OPPOSED_A_WITNESS, OUTPUT_A_WITNESS, JOINT_A_WITNESS)
    assert 'private_coupling' not in c or c['virtual']
    if c['virtual']:
        assert c['domain']==209 and c['prefix']=='/session287/ac_onset'
        return
    assert c['domain']==0 and c['prefix']=='' and c['recording_basis']=='feedback'
    if recorder and c.get('hardware_scope')=='readonly_recording':
        return
    assert c['hardware_scope']=='finite_ac_onset' and c['fault']=='none'
    evidence=c['hardware_admission'];payload=Path(evidence['path']).read_bytes()
    assert hashlib.sha256(payload).hexdigest()==evidence['sha256']
    gate=json.loads(payload)
    assert gate['passed'] and gate['scope']=='one finite A/C onset and brake; B disabled'
    for key in ('output','coordination','direction','origins','epoch','software','policy','contract','limits'):
        assert gate[key]==c[key]
    assert gate.get('onset_witness')==c.get('onset_witness')


def codes(data):
    if len(data) != 8:
        raise ValueError('Eight-byte MIT frame required')
    return (data[0]*256+data[1], data[2]*16+data[3]//16,
            data[3]%16*256+data[4], data[5]*16+data[6]//16,
            data[6]%16*256+data[7])


def validate_wire(axis, data):
    p, v, k, d, t = codes(data)
    assert axis in (1, 3) and p == 32767 and k == 0
    # Driver enable/withdraw neutral is permitted; causal audit binds its use.
    if (v, d, t) == (2047, 0, 2047):
        return (p, v, k, d, t)
    if axis == 1:
        assert (v, d, t) in ((2047, 491, 2049), (2048, 491, 2046))
    else:
        assert v in (2047, 2048) and d == 128 and 1975 <= t <= 2120
    return (p, v, k, d, t)


def validate_target(axis, sequence, target, direction):
    from onset_policy import Target
    assert type(sequence) is int and 1 <= sequence <= 1792
    tick = sequence-1
    # A has a fixed global phase. C can enter its fixed brake at any tick.
    a = Target(0, 2048, 128, 0, 2047, 2048 if tick%2 else 2047,
               491, 2046 if tick%2 else 2049)
    if axis == 1:
        assert target == a.parameters(1)
        return
    assert axis == 3 and direction in (-1, 1)
    candidates = []
    for parity in (0, 1):
        neutral = 2047 if parity else 2048
        v = 2048 if parity else 2047
        candidates.append(Target(2, neutral, 128, 0, v, 0, 0, 0).parameters(3))
        if 100 <= tick < 1540 and parity == tick%2:
            rise = direction*(1+(tick-100)//20)
            candidates.append(Target(1, neutral+rise, 128, 0, v, 0, 0, 0).parameters(3))
    assert target in candidates
