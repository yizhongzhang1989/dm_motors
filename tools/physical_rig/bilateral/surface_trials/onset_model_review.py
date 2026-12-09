"""Saved-only independent review of the fixed 491/128 onset experiment model."""
import csv
import json
from pathlib import Path
import numpy as np
import yaml
import struct
import math
from output_motion_review import OutputMotionReview
from joint_motion_review import CompactMotionReview

POSITION_BIN = 25 / 65535
VELOCITY_BIN = 100 / 4095


def read(path):
    return json.loads(Path(path).read_text())


def decode(frame):
    b = bytes.fromhex(frame)
    assert len(b) == 8
    code = [b[0]*256+b[1], b[2]*16+(b[3]>>4), (b[3]&15)*256+b[4],
            b[5]*16+(b[6]>>4), (b[6]&15)*256+b[7]]
    value = [code[0]*25/65535-12.5, code[1]*100/4095-50,
             code[2]*500/4095, code[3]*5/4095, code[4]*20/4095-10]
    return code, value


def review(folder):
    folder = Path(folder)
    run, result, cfg, model = [read(folder/name) for name in ['RUN.json', 'RESULT.json', 'case.json', 'models.json']]
    assert run['child_exit_confirmed'] and run['returncode'] in (0, 2)
    integrator = cfg.get('coupling_integrator', 'held_force')
    substeps = cfg.get('coupling_substeps', 1)
    assert integrator in ('held_force', 'discrete_gradient')
    assert type(substeps) is int and (substeps == 1 or (integrator == 'discrete_gradient' and substeps in (2, 4)))
    if integrator == 'discrete_gradient':
        assert result['coupling_integrator'] == integrator and result['coupling_substeps'] == substeps
        assert 0 <= result['coupling_max_force_residual'] <= 1e-10
        assert 0 <= result['coupling_max_work_residual'] <= 1e-12
        assert result['coupling_dissipation'] >= 0 and 1 <= result['coupling_max_iterations'] <= 16
        assert 0 <= result['coupling_max_event_depth'] <= 20
        assert result['coupling_steps'] >= round(result['finish']*32000)*substeps
        assert 1e-12 < result['coupling_minimum_step'] <= 1/32000+1e-12
    assert cfg['profile'] == 'historical_491_128' and cfg['damped_A']
    onset_axis = cfg.get('onset_axis', 3)
    assert onset_axis in (1, 3)
    joint_motion = cfg.get('onset_sensor') == 'output81_joint_motion'
    output_motion = cfg.get('onset_sensor') in ('output81_motion', 'output81_joint_motion')
    candidate = any(k in cfg for k in ('candidate_c_damping_code', 'candidate_c_reserve', 'candidate_c_brake_damping_code'))
    c_damping = cfg['candidate_c_damping_code'] if candidate else 128
    c_brake_damping = cfg.get('candidate_c_brake_damping_code', c_damping)
    c_reserve = cfg['candidate_c_reserve'] if candidate else .006
    capped_direct_a = 'candidate_direct_a_max_rise' in cfg
    a_rise_cap = cfg.get('candidate_direct_a_max_rise',72)
    assert not capped_direct_a or (type(a_rise_cap) is int and a_rise_cap==40 and candidate and
                                   cfg.get('candidate_direct_a_drive') is True and joint_motion and c_reserve==.040)
    delay_profile = cfg.get('candidate_delay_profile', 'none')
    assert delay_profile in ('none', 'c14_only', 'pulse80_14')
    delayed_c, pulse_drive = delay_profile != 'none', delay_profile == 'pulse80_14'
    local_cutoff = 'candidate_pulse_cutoff_lag_ticks' in cfg
    assert not delayed_c or (capped_direct_a and c_damping == c_brake_damping == 14)
    active_travel_limit = .050 if capped_direct_a else .020
    controlled=cfg.get('controlled_stop_profile','none')!='none'
    policy_controlled=controlled and cfg.get('controlled_stop_trigger')=='policy_brake'
    source_loss_brake = 'source_loss_brake_ticks' in cfg or controlled
    assert not controlled or (local_cutoff and cfg['controlled_stop_ticks']==16000 and 'source_loss_brake_ticks'not in cfg)
    assert not source_loss_brake or (capped_direct_a and (controlled or cfg['source_loss_brake_ticks']==448) and
                                     (policy_controlled or cfg['pause_source_tick']>0) and cfg['source_loss_brake_dispatch_delay_ticks'] in (0,128))
    assert not source_loss_brake or not delayed_c or (pulse_drive and cfg.get('source_loss_brake_profile')=='delay_80_14')
    assert not candidate or (cfg['offline_only'] and output_motion and cfg['c_travel_reserve'] and
                             c_damping in ((14,) if delayed_c else (128, 327)) and
                             c_brake_damping in ((14,) if delayed_c else (128, 327)) and (c_reserve in (.006, .010) or capped_direct_a))
    position_ramp = cfg.get('candidate_c_position_ramp', False)
    soft_takeup = cfg.get('candidate_c_soft_takeup', False)
    split_drive = cfg.get('candidate_split_drive', False)
    direct_a_drive = cfg.get('candidate_direct_a_drive', False)
    a_position_ramp = cfg.get('candidate_a_position_ramp', False)
    assert not split_drive or (candidate and not position_ramp and c_damping == 128 and
                              c_brake_damping == 128 and c_reserve == .006)
    assert not direct_a_drive or (candidate and not split_drive and not position_ramp and c_damping == (14 if delayed_c else 128) and
                                 c_brake_damping == (14 if delayed_c else 128) and (c_reserve == .006 or capped_direct_a))
    assert not a_position_ramp or (candidate and not direct_a_drive and not split_drive and not position_ramp and
                                  c_damping == c_brake_damping == 128 and c_reserve == .010 and abs(cfg['origins'][0]) < 12.)
    assert not soft_takeup or position_ramp
    a_loading_damping = cfg.get('candidate_a_loading_damping_code', 491)
    assert a_loading_damping == 491 or (position_ramp and a_loading_damping in (655, 819))
    assert not position_ramp or (candidate and c_damping in (128, 327) and c_brake_damping == 128 and c_reserve == .010)
    native_by_tick = {}
    if output_motion:
        assert onset_axis == 1 and cfg['native_motion_scale'] in (0., 1.)
        assert 0 <= cfg['native_source_age_ticks'] <= 224 and 0 <= cfg['native_phase_ticks'] < 256
        assert 0 <= cfg['native_noise_amplitude'] <= .0002
        with (folder/'native-output.csv').open() as stream:
            native_rows = list(csv.DictReader(stream))
        native_reference = OutputMotionReview(result['source_start'], -cfg['direction'])
        compact_reference = CompactMotionReview(result['source_start'], -cfg['direction']) if joint_motion else None
        for index, row in enumerate(native_rows):
            seq = int(row['sequence']); tick = int(row['source_tick'])
            assert seq == index+1
            times = [float(row[key]) for key in ('requested','sampled','received','available','decision')]
            assert times == sorted(times)
            request = result['source_start'] + cfg['native_phase_ticks']/32000 + index*.008
            command_delay = cfg.get('a_command_delay_ticks', cfg['command_delay_ticks'])/32000
            feedback_delay = cfg.get('a_feedback_delay_ticks', cfg['feedback_delay_ticks'])/32000
            expected = [request, request+command_delay, request+command_delay+feedback_delay,
                        request+command_delay+feedback_delay+cfg['native_source_age_ticks']/32000]
            assert max(abs(a-b) for a,b in zip(times[:4], expected)) < 2e-12
            noise = (-1 if seq%2 else 1)*cfg['native_noise_amplitude']
            value = cfg['origins'][0]+cfg['native_motion_scale']*(float(row['encoder'])-cfg['origins'][0])+noise
            assert float(row['position']) == struct.unpack('<f',struct.pack('<f',value))[0]
            assert times[-1]-times[2] < .020
            native_by_tick.setdefault(tick, []).append(row)
    host=read(cfg['host_timing']) if cfg.get('host_timing') else None
    assert onset_axis == 3 or host is None or 0 <= cfg['onset_a_feedback_age_ticks'] <= 576
    source_time=lambda index:result['source_start']+index*.002+(host['decisions'][index%len(host['decisions'])][0]/32000 if host else 0.)
    effective = yaml.safe_load((folder/'effective.yaml').read_text())
    for i, axis in enumerate([1, 3]):
        expected = dict(model['defaults']['parameters'], **model['motors'][f'motor_{axis}']['parameters'])
        expected.update(initial_position=cfg['origins'][i], initial_velocity=0., integration_step=1/32000.)
        assert effective[f'motor_{axis}'] == expected
    commands = np.atleast_1d(np.genfromtxt(folder/'commands.csv', delimiter=',', names=True))
    with (folder/'codes.csv').open() as stream:
        encoded = list(csv.DictReader(stream))
    assert len(commands) == len(encoded)
    assert all(np.isfinite(commands[n]).all() for n in commands.dtype.names)
    assert np.array_equal(commands['source_tick'], np.arange(len(commands)))
    if len(commands):
        assert np.max(abs(commands['time']-np.array([source_time(i) for i in range(len(commands))]))) < 2e-12
        assert np.max(abs(commands['feedback_arrived']-commands['feedback_sample']-cfg['feedback_delay_ticks']/32000)) < 2e-12
        assert np.all(commands['feedback_arrived'] <= commands['time']+1e-12)
        if host:
            for i,row in enumerate(commands):
                time_tick=round(row['time']*32000);age=host['decisions'][i%len(host['decisions'])][1]
                expected_sample=((time_tick-age-cfg['feedback_delay_ticks'])//64)*64
                assert abs(row['feedback_sample']-expected_sample/32000)<2e-12
            assert np.max(commands['time']-commands['feedback_arrived'])<.020
        else:assert np.max(commands['time']-commands['feedback_arrived']) < .002+1e-12
    else:
        assert cfg['pause_source_tick'] == 0
    period = 25*65536/65535
    native = (cfg['origins'][0 if onset_axis == 1 else 1]+12.5)%period-12.5
    baseline = int((native+12.5)*65535/25)*25/65535-12.5
    c_native = (cfg['origins'][1]+12.5)%period-12.5
    c_baseline = int((c_native+12.5)*65535/25)*25/65535-12.5
    crossing = last_rx = brake = None
    position_count = velocity_count = reason = 0
    max_full_error = 0.
    position_reference, position_speed = cfg['origins'][1], .006
    takeup_last_receive, takeup_samples, takeup_moving = None, 0, False
    for row, wire in zip(commands, encoded):
        tick = int(row['source_tick'])
        receive = float(wire['a_receive']) if onset_axis == 1 else row['feedback_arrived']
        observed_position = float(wire['a_q']) if onset_axis == 1 else row['q']
        observed_velocity = float(wire['a_v']) if onset_axis == 1 else row['v']
        observed_direction = -cfg['direction'] if onset_axis == 1 else cfg['direction']
        if onset_axis == 1:
            delay = cfg.get('a_feedback_delay_ticks', cfg['feedback_delay_ticks']) / 32000
            sample = receive-delay
            assert abs(sample*500-round(sample*500)) < 1e-10
            extra_age = cfg['onset_a_feedback_age_ticks']/32000 if host else 0.
            expected_sample = ((round(row['time']*32000)-round(extra_age*32000)-round(delay*32000))//64)*64
            assert abs(sample-expected_sample/32000) < 2e-12
            assert extra_age-1e-12 <= row['time']-receive < extra_age+.002+1e-12
        assert last_rx is None or receive>=last_rx
        if output_motion:
            if joint_motion:
                compact_reference.observe(receive, int(round((receive-delay)*500))+1, observed_position, observed_velocity)
            for native_row in native_by_tick.get(tick, []):
                assert abs(float(native_row['decision'])-row['time']) < 2e-12
                evidence = native_reference.observe(float(native_row['received']), int(native_row['sequence']), float(native_row['position']))
                if brake is None:
                    if reason == 6 and not evidence['sustained']:
                        reason = 0
                    if evidence['opposite']:
                        reason = 3
                    if evidence['sustained'] and reason == 0:
                        reason = 6
            if joint_motion and brake is None:
                supported = (native_reference.last is not None and
                             0 <= row['time']-native_reference.last[0] < .020 and
                             native_reference.evidence['sustained'] and
                             compact_reference.evidence(float(row['time']))['supported'])
                if reason == 6 and not supported:
                    reason = 0
                if reason == 0 and supported:
                    reason = 6
        elif brake is None and receive != last_rx and receive >= result['source_start']+.2:
            if last_rx is not None and receive-last_rx >= .020:
                crossing = None
                position_count = velocity_count = 0
            progress = observed_direction*(observed_position-baseline)
            centered = observed_direction*(observed_velocity+50/4095)
            if progress <= -4*POSITION_BIN:
                reason = 3
            if progress >= 4*POSITION_BIN-1e-12:
                if position_count == 0:
                    crossing = receive
                position_count += 1
                if position_count >= 3 and receive-crossing >= .020-1e-12 and reason == 0:
                    reason = 1
            else:
                position_count, crossing = 0, None
            if centered >= 4*VELOCITY_BIN-1e-12:
                velocity_count += 1
                if velocity_count >= 2 and reason == 0:
                    reason = 2
            else:
                velocity_count = 0
        last_rx = receive
        if brake is None and cfg.get('c_travel_reserve', False):
            assert onset_axis == 1
            if abs(row['q']-c_baseline) >= c_reserve:
                reason = 5
        if brake is None and (reason or tick >= 1540):
            brake = tick
            reason = reason or 4
        phase = 0 if tick < 100 else 1
        phase_tick = tick
        if brake is not None:
            phase, phase_tick = 2, tick-brake
            assert phase_tick < 252
        rise = cfg['direction']*(1+(tick-100)//20) if phase == 1 else 0
        expected_c = [32767, 2048 if phase_tick%2 else 2047, 0, c_brake_damping if phase == 2 else c_damping,
                      (2047 if phase_tick%2 else 2048)+rise]
        if a_position_ramp:
            expected_c[4] = 2047 if phase_tick%2 else 2048
        if position_ramp:
            expected_c[4] = 2047 if phase_tick%2 else 2048
            if phase == 1:
                reference = cfg['origins'][1]+cfg['direction']*.030*(tick-100)*.002
                if soft_takeup:
                    if receive != takeup_last_receive:
                        takeup_last_receive = receive
                        directed = -cfg['direction']*(observed_velocity+50/4095)
                        takeup_samples = takeup_samples+1 if directed >= 2*VELOCITY_BIN-1e-12 else 0
                        if takeup_samples >= 2:
                            takeup_moving = True
                    if takeup_moving:
                        position_speed = min(.030,position_speed+.00048)
                    if tick > 100:
                        position_reference += cfg['direction']*position_speed*.002
                    reference = position_reference
                cap = row['q']+cfg['direction']*(.016 if soft_takeup else .020)
                target = min(reference,cap) if cfg['direction']>0 else max(reference,cap)
                expected_c[0] = math.floor((target+12.5)*65535/25)
                expected_c[2] = 164
        expected_a = [32767, 2048 if tick%2 else 2047, 0, 491, 2046 if tick%2 else 2049]
        if pulse_drive:
            expected_a[3:5] = [80, 2047 if tick%2 else 2048]
        if a_position_ramp and phase == 1:
            reference = cfg['origins'][0]-cfg['direction']*.030*(tick-100)*.002
            cap = float(wire['a_q'])-cfg['direction']*.009
            target = min(reference,cap) if cfg['direction']<0 else max(reference,cap)
            expected_a[0] = math.floor((target+12.5)*65535/25)
            expected_a[2] = 410
        if position_ramp and phase == 1:
            expected_a[3] = a_loading_damping
        if split_drive and phase == 1:
            a_increment = cfg['direction'] * ((1+(tick-100)//20)//3)
            expected_c[4] -= a_increment
            expected_a[4] -= a_increment
        if direct_a_drive and phase == 1:
            a_increment = cfg['direction'] * (1+(tick-100)//20)
            expected_c[4] -= a_increment
            expected_a[4] -= cfg['direction'] * ((40 if tick-100 < 3 else 5) if pulse_drive else min(1+(tick-100)//20,a_rise_cap))
        ac, av = decode(wire['a_frame'])
        cc, cv = decode(wire['c_frame'])
        assert ac == expected_a and cc == expected_c
        assert row['phase'] == phase and row['reason'] == reason and row['code'] == cc[4]
        assert float(wire['time']) == row['time'] and int(wire['source_tick']) == tick
        assert float(wire['a_receive']) <= row['time']
        af = av[3]*(av[1]-float(wire['a_v']))+av[4]
        if a_position_ramp:
            af += av[2]*(av[0]-float(wire['a_q']))
        cf = cv[2]*(cv[0]-row['q'])+cv[3]*(cv[1]-row['v'])+cv[4]
        max_full_error = max(max_full_error, abs(af-float(wire['a_full'])), abs(cf-row['full']))
        assert abs(af) <= .8 and abs(cf) <= .8
    assert max_full_error < 2e-12
    assert (brake if brake is not None else -1) == result['brake_tick'] and reason == result['reason']
    if result['nominal_done']:
        assert len(commands) == brake+252
        assert abs(result['fd_sent']-source_time(len(commands))) < 2e-12
    elif result['completed']:
        assert result['brake_tick']==len(commands)-1 if policy_controlled else cfg['pause_source_tick']==len(commands)
        if len(commands):
            assert abs(result['fd_sent']-commands[-1]['time']-(.5 if policy_controlled else .522 if controlled else .036 if source_loss_brake else .022)) < 2e-12
        else:
            assert abs(result['fd_sent']-.150) < 2e-12
    assert result['finish']-result['disabled'] >= 2.1-1e-12
    dispatches=None;cutoff_rows=[];cutoff_review=None
    if host:
        with (folder/'dispatches.csv').open() as stream:dispatches=list(csv.DictReader(stream))
        expected=[];count=len(host['decisions'])
        # Physical envelope checks run after this tick's scheduled dispatches.
        # A first physical failure may therefore send FD on the same tick as
        # a valid target. Nominal/source-expiry FD runs before dispatch instead.
        physical_fd_tick = (result['failure'] in ('true_speed', 'true_travel', 'true_motor_torque') and
                            result['failure_tick'] == round(result['fd_sent']*32000))
        for base in range(0,1792,count):
            for time,axis,source,age in host['sends']:
                seq=base+source;sent=result['source_start']+(base*64+time)/32000
                before_fd = sent < result['fd_sent']-1e-12
                same_physical_tick = physical_fd_tick and abs(sent-result['fd_sent']) < 1e-12
                before_brake=result.get('source_loss_brake_started',-1)<0 or sent<result['source_loss_brake_started']-1e-12
                if seq<len(commands) and (before_fd or same_physical_tick) and before_brake:expected.append((sent,axis,seq,age))
        expected.sort(key=lambda row:row[0])
        if local_cutoff:
            from pulse_cutoff_review import review_cutoff
            expected,cutoff_rows,cutoff_review=review_cutoff(folder,cfg,result,encoded,expected,decode)
        assert len(expected)==len(dispatches)
        for actual,(sent,axis,seq,age) in zip(dispatches,expected):
            assert abs(float(actual['time'])-sent)<2e-12 and int(actual['axis'])==axis and int(actual['source_tick'])==seq
            assert abs(float(actual['source_time'])-source_time(seq))<2e-12
            assert actual['frame']==encoded[seq]['a_frame' if axis==1 else 'c_frame']
            delay=cfg.get('a_feedback_delay_ticks',cfg['feedback_delay_ticks']) if axis==1 else cfg['feedback_delay_ticks']
            sampled=((round(sent*32000)-age-delay)//64)*64/32000
            assert abs(float(actual['feedback_sample'])-sampled)<2e-12 and abs(float(actual['feedback_arrived'])-sampled-delay/32000)<2e-12
            assert 0<=sent-float(actual['feedback_arrived'])<.020
            _,values=decode(actual['frame']);full=values[2]*(values[0]-float(actual['q']))+values[3]*(values[1]-float(actual['v']))+values[4]
            assert abs(full-float(actual['full']))<2e-12 and abs(full)<=.8
        ledger_frames=[v for v in dispatches if int(v['axis'])==1]
        if local_cutoff:
            ledger_frames=cutoff_rows+ledger_frames
            ledger_frames.sort(key=lambda row:float(row['time']))
    else:ledger_frames=encoded
    brake_rows=[];brake_review=None
    if source_loss_brake:
        from source_loss_brake_review import review_brake
        brake_rows,brake_review=review_brake(folder,cfg,result,commands,decode)
        if not host:
            ledger_frames=[dict(time=row['time'],source_time=row['time'],frame=row['a_frame']) for row in encoded]
        ledger_frames += [dict(time=row['send'],source_time=row['send'],frame=row['frame'],guardian_brake=True,
                               **(dict(requested_torque=row['requested_torque'])if controlled else {}))
                          for row in brake_rows if int(row['axis'])==1]
        ledger_frames.sort(key=lambda row:float(row['time']))
    ledger = np.atleast_1d(np.genfromtxt(folder/'A-residual.csv', delimiter=',', names=True))
    assert len(ledger) == len(ledger_frames)+1 and ledger[-1]['mode'] == 2 and np.all(ledger['fault'] == 0)
    identity_rows=None
    if source_loss_brake or local_cutoff:
        with (folder/'A-residual.csv.sources.csv').open() as stream:identity_rows=list(csv.DictReader(stream))
        assert len(identity_rows)==len(ledger)
    previous_identity=None
    previous, ledger_error = None, 0.
    for i, row in enumerate(ledger):
        settled = 0. if previous is None else previous['residual']+(previous['requested']-previous['decoded'])*row['hold_ns']*1e-9
        if row['mode'] == 1:
            source_reset=False
            if identity_rows is not None:
                identity=identity_rows[i];braking=ledger_frames[i].get('guardian_brake',False)
                expected_identity=('model-guardian-brake','model-guardian-publisher') if braking else ('model-A','model-publisher-A')
                if ledger_frames[i].get('cutoff',False):expected_identity=('model-cutoff','model-cutoff-publisher')
                assert (identity['source_id'],identity['publisher_id'])==expected_identity
                assert int(identity['tick'])==row['tick'] and int(identity['mode'])==1
                source_reset=previous_identity!=expected_identity
                assert int(identity['source_reset'])==int(source_reset)
                previous_identity=expected_identity
            ac, av = decode(ledger_frames[i]['frame' if host or source_loss_brake else 'a_frame'])
            if host or source_loss_brake:
                assert row['tick']==round(float(ledger_frames[i]['time'])*32000)
                assert row['source_tick']==round(float(ledger_frames[i]['source_time'])*32000)
                assert row['hold_ns']==(0 if previous is None else (row['tick']-previous['tick'])*31250)
            assert row['selected'] == ac[4] and row['selected'] in (row['lower'], row['lower']+1)
            requested=float(ledger_frames[i]['requested_torque'])if controlled and ledger_frames[i].get('guardian_brake') else av[4]
            assert abs(row['requested']-requested) < 2e-15 and abs(row['decoded']-av[4]) < 2e-15
            if source_reset:
                ledger_error=max(ledger_error,abs(row['discarded']-settled),abs(row['residual']))
            else:ledger_error = max(ledger_error, abs(row['residual']-settled))
            previous = row
        else:
            if identity_rows is not None:
                identity=identity_rows[i]
                assert int(identity['mode'])==2 and int(identity['tick'])==row['tick']
                assert not identity['source_id'] and not identity['publisher_id']
                previous_identity=None
            ledger_error = max(ledger_error, abs(row['discarded']-settled))
            previous = None
    assert ledger_error < 2e-12
    endpoint = None
    if controlled: endpoint=brake_review.get('endpoint')
    if result['nominal_done']:
        tail = commands[commands['time'] >= result['fd_sent']-.1]
        a_tail = [float(v['a_v']) for v in encoded if float(v['time']) >= result['fd_sent']-.1]
        endpoint = dict(C_position_span=float(np.ptp(tail['q'])),
                        C_centered_speed=float(np.max(abs(tail['v']+50/4095))),
                        A_centered_speed=float(np.max(abs(np.asarray(a_tail)+50/4095))))
        endpoint['passed'] = (endpoint['C_position_span'] <= 2*POSITION_BIN and
                              endpoint['C_centered_speed'] <= VELOCITY_BIN+1e-12 and
                              endpoint['A_centered_speed'] <= VELOCITY_BIN+1e-12)
    trace = np.atleast_1d(np.genfromtxt(folder/'trace.csv', delimiter=',', names=True))
    assert all(np.isfinite(trace[n]).all() for n in trace.dtype.names)
    assert np.all(np.diff(trace['time']) > 0)
    assert np.all(trace['status_c'][trace['time'] >= result['disabled']] == 0)
    assert trace['time'][-1]-result['disabled'] > 2.099
    if result['completed']:
        assert run['returncode'] == 0
        for i, axis in enumerate(['a', 'c']):
            assert result['axes'][i]['speed'] < .5 and result['axes'][i]['travel'] < .2 and result['axes'][i]['torque'] < .8
            assert np.max(abs(trace['q'+axis][trace['time'] < result['disabled']]-cfg['origins'][i])) < active_travel_limit
    checked = dict(passed=result['completed'] and (endpoint is None or endpoint['passed']),
                   physical_completed=result['completed'], nominal_done=result['nominal_done'],
                   onset_reason=reason, onset_qualified=reason == 6 if output_motion else reason in [1, 2], endpoint=endpoint,
                   source_ticks=len(commands), max_full_reconstruction_error=max_full_error,
                   max_ledger_error=ledger_error, hardware_admission=False)
    if (folder/'lifecycle.csv').exists():
        with (folder/'lifecycle.csv').open() as stream:
            lifecycle = list(csv.DictReader(stream))
        fd_times = []
        for axis in [1, 3]:
            delay = cfg.get('a_command_delay_ticks', cfg['command_delay_ticks'])/32000 if axis == 1 else cfg['command_delay_ticks']/32000
            applied = [row for row in lifecycle if int(row['axis']) == axis]
            expected = [(.1+delay, '7fff7ff0000007ff', 0)]
            if cfg.get('omit_enable_axis', 0) != axis:
                expected.append((.1+delay, 'fffffffffffffffc', 1))
            if axis==1:
                for row in cutoff_rows:expected.append((float(row['time'])+delay,row['frame'],1))
            if host:
                for row in dispatches:
                    if int(row['axis'])==axis:expected.append((float(row['time'])+delay,row['frame'],1))
            else:
                for row in encoded:
                    expected.append((float(row['time'])+delay, row['a_frame' if axis == 1 else 'c_frame'], 1))
            for row in brake_rows:
                if int(row['axis'])==axis:expected.append((float(row['apply']),row['frame'],1))
            expected.append((result['fd_sent']+delay, 'fffffffffffffffd', 0))
            if local_cutoff:expected.sort(key=lambda row:row[0])
            assert len(applied) == len(expected)
            for actual, (time, frame, status) in zip(applied, expected):
                assert abs(float(actual['time'])-time) < 2e-12
                assert actual['frame'] == frame and int(actual['status']) == status
            fd_times.append(float(applied[-1]['time']))
        assert abs(result['disabled']-max(fd_times)) < 2e-12
        checked['lifecycle'] = dict(applied_frames=len(lifecycle), FD_times=fd_times,
                                    final_disable_time=result['disabled'], two_axes_confirmed=True)
    if host:
        checked['host_timing']=dict(dispatches=len(dispatches),maximum_source_to_send_ms=max(((float(v['time'])-float(v['source_time']))*1000 for v in dispatches),default=0.),
                                    physical_command_transit_ms=cfg['command_delay_ticks']/32,
                                    periodic_stress_only=True)
    if onset_axis == 1:
        checked['onset_axis'] = 1
        checked['A_actual_motion_rad'] = float(np.max(abs(trace['qa']-cfg['origins'][0])))
        checked['C_actual_motion_rad'] = float(np.max(abs(trace['qc']-cfg['origins'][1])))
    if output_motion:
        # The final Done decision can consume samples but cannot change a
        # brake reason already latched 252 ticks earlier.
        assert set(native_by_tick) <= set(range(len(commands)+(1 if result['nominal_done'] else 0)))
        for row in native_by_tick.get(len(commands), []):
            assert result['nominal_done'] and abs(float(row['decision'])-result['fd_sent']) < 2e-12
            native_reference.observe(float(row['received']), int(row['sequence']), float(row['position']))
        checked['output_witness'] = dict(samples=len(native_rows), cadence_hz=125,
            sensor_hypothesis='float32 ideal output position or fixed sensor; uncalibrated against actual rotor/output transfer',
            fixed_sensor=cfg['native_motion_scale']==0, independent_window_check=True)
    if source_loss_brake:checked['source_loss_brake']=brake_review
    if local_cutoff:checked['pulse_cutoff']=cutoff_review
    return checked
