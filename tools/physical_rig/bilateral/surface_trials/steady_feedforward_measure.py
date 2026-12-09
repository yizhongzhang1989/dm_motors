"""Saved-data analysis of the separately qualified large, moving withdrawal.

No motor I/O. Requires a successful raw CAN audit of these exact files. The
release origin is the first actual C zero-gain wire frame, not C disable.
Reported C torque includes the coupled loading actuator and is not hand force.
"""
import argparse
import csv
import importlib.util
import json
from pathlib import Path

import numpy as np
from scipy.signal import savgol_filter

import steady_feedforward_v2 as wave
from measure import LOWER, UPPER, ref
from moving_windows import METRIC, METRIC_SHA


def checked_json(reference):
    assert ref(reference['path']) == reference
    return json.loads(Path(reference['path']).read_text())


def analyze(trial, audit_path):
    audit = json.loads(audit_path.read_text())
    assert audit['completed'] and audit['finite_protocol_qualified']
    manifest = checked_json(audit['input_manifest'])
    assert Path(manifest['trial_directory']).resolve() == trial.resolve()
    used = ('config.json', 'result.json', 'monitor-result.json', 'C-plan.csv',
            'data/feedback.jsonl', 'data/wire.jsonl')
    for name in used:
        assert manifest['files'][name] == ref(trial/name)
    config, parent, monitor = [json.loads((trial/name).read_text()) for name in used[:3]]
    assert parent['execution_complete'] and parent['parent_stop_confirmed']
    assert monitor['success'] and monitor['stop_confirmed']
    assert checked_json(config['monitor_config'])['limits'] == dict(speed=.5, travel=.20, torque=.8)
    with (trial/'C-plan.csv').open() as stream:
        plan = list(csv.DictReader(stream))
    assert len(plan) == 13001
    anchor = int((float(plan[0]['position'])+12.5)*65535/25)
    peak=int((float(plan[500]['torque'])+10)*4095/20)-2047
    wave.checked_peak(peak)
    for i, row in enumerate(plan):
        assert float(row['time']) == i/500. and int(row['axis']) == 3
        assert int((float(row['position'])+12.5)*65535/25) == wave.code(anchor, i)
        assert float(row['torque'])==wave.torque_request(i,peak) and float(row['velocity'])==0.
    start = monitor['C26']['plan_started']
    zero = audit['C_zero_FD']['first_raw_zero']
    disable = audit['C_zero_FD']['actual_fd_tx']
    assert zero == monitor['C26']['first_raw_zero'] and 26 <= zero-start < 26.09
    assert disable-zero >= .1 and monitor['stop_requested'] >= zero+5
    zeros = []
    for row in map(json.loads, (trial/'data/wire.jsonl').open()):
        if (row['kind'] == 'TX' and row['can_id'] == 3
                and row['data_hex'] == '7fff7ff0000007ff'):
            stamp = row['received_steady']*1e-9
            if stamp >= start+26:
                zeros.append(stamp)
    assert zeros and min(zeros) == zero
    samples = {a: [] for a in (1, 2, 3)}
    for row in map(json.loads, (trial/'data/feedback.jsonl').open()):
        if start-.23 < row['receive_time'] < zero+5.03:
            samples[row['axis']].append(tuple(row[key] for key in
                ('receive_time', 'position', 'velocity', 'torque', 'feedback_count')))
    support = {}
    for axis, rows in samples.items():
        values = np.asarray(rows).T
        t, count = values[0], values[4]
        assert np.all(np.diff(t) > 0) and np.all(np.diff(count) == 1)
        assert t[0] <= start-.2 and t[-1] >= zero+5 and np.max(np.diff(t)) < .02
        samples[axis] = values
        support[axis] = dict(samples=len(t), max_gap_s=float(np.max(np.diff(t))))

    def interpolate(grid):
        assert all(v[0, 0] <= grid[0] <= grid[-1] <= v[0, -1] for v in samples.values())
        return {axis: np.asarray([np.interp(grid, v[0], x) for x in v[1:4]])
                for axis, v in samples.items()}

    t = np.arange(13000)/500.
    data = interpolate(start+t)
    q, torque = {a:v[0] for a,v in data.items()}, {a:v[2] for a,v in data.items()}
    clearance = float(np.min(np.minimum(q[2]-LOWER, UPPER-q[2])))
    assert clearance > .15
    plateaus=[]
    for begin,end,rate in wave.PLATEAUS:
        mask=(t>=begin)&(t<end);assert np.count_nonzero(mask)==2500
        delta=np.diff(savgol_filter(q[3],101,2)[mask]);effort=torque[3][mask]
        work=.5*(effort[1:]+effort[:-1])*delta;path=float(np.sum(abs(delta)))
        speeds={a:float(np.polyfit(t[mask]-begin,x[mask]-x[mask][0],1)[0])for a,x in q.items()}
        span={a:float(np.ptp(x[mask])*1000)for a,x in q.items()}
        plateaus.append(dict(begin_s=begin,end_s=end,requested_C_rate=rate,position_OLS_rates=speeds,span_mrad=span,
            steady_tracking_verified=all(span[a]>=25 and .8<=speeds[a]/(rate if a==3 else -rate)<=1.2 for a in (1,2,3)),
            C_abs_effort_median_Nm=float(np.median(abs(effort))),C_abs_effort_p95_Nm=float(np.percentile(abs(effort),95)),
            C_signed_work_J=float(np.sum(work)),C_smoothed_path_rad=path,C_work_per_path_Nm=float(np.sum(work)/path)))
    # Compare effort only at matched actual master speeds. Derive speed from
    # smoothed position; raw velocity and position remain the guard evidence.
    speed = abs(savgol_filter(q[1], 101, 2, deriv=1, delta=.002))
    speed_bins = []
    for lo,hi in zip((0,.02,.04,.06,.08,.12),(.02,.04,.06,.08,.12,.20)):
        mask = (t>=3)&(t<23)&(speed>=lo)&(speed<hi)
        speed_bins.append(dict(A_speed_rad_s=[lo,hi], duration_s=float(np.sum(mask)*.002),
            C_abs_effort_median_Nm=float(np.median(abs(torque[3][mask]))) if np.any(mask) else None,
            C_abs_effort_p95_Nm=float(np.percentile(abs(torque[3][mask]),95)) if np.any(mask) else None))
    assert ref(METRIC)['sha256'] == METRIC_SHA
    spec = importlib.util.spec_from_file_location('frozen_large_release_metric', METRIC)
    metric = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(metric)
    windows = []
    for begin in range(3,22):
        mask = (t>=begin)&(t<begin+5)
        assert np.count_nonzero(mask) == 2500
        windows.append(dict(begin_s=begin, relative=metric.metric(q[1][mask]-q[2][mask])))
    for row in plateaus:
        mask=(t>=row['begin_s'])&(t<row['end_s']);row['relative_metrics']=metric.metric(q[1][mask]-q[2][mask])
    rtime = np.arange(-100,2501)/500.
    release = interpolate(zero+rtime)
    qzero = {a:x[0,100] for a,x in release.items()}
    rel = release[1][0]-release[2][0]
    stages = {}
    for duration in (.1,.5,1.,5.):
        mask = (rtime>=0)&(rtime<=duration)
        stages[str(duration)] = dict(
            delta_q_mrad={a:float((v[0][mask][-1]-qzero[a])*1000) for a,v in release.items()},
            max_excursion_mrad={a:float(np.max(abs(v[0][mask]-qzero[a]))*1000) for a,v in release.items()},
            peak_reported_abs_velocity_rad_s={a:float(np.max(abs(v[1][mask]))) for a,v in release.items()},
            relative_max_change_mrad=float(np.max(abs(rel[mask]-rel[100]))*1000))
    before = dict(delta_q_last_200ms_mrad={a:float((v[0,100]-v[0,0])*1000) for a,v in release.items()},
        median_velocity_last_20ms_rad_s={a:float(np.median(v[1,90:100])) for a,v in release.items()})
    moving = all(abs(x)>1 for x in before['delta_q_last_200ms_mrad'].values())
    return dict(trial=trial.name, C_loading_feedforward_peak_code=peak, params=parent['actual_parameters'],
        actual_moving_withdrawal_witness=moving, before=before,
        zero_origin=zero, disable_after_zero_s=disable-zero, release_stages=stages,
        first_zero_5s_relative=metric.metric(rel[100:2600]), plateaus=plateaus, speed_bins=speed_bins,
        moving_windows=windows, minimum_clearance_rad=clearance, support=support,
        sources={name:ref(trial/name) for name in used}, audit=ref(audit_path),
        analyzer=ref(__file__), waveform=ref(wave.__file__), metric=ref(METRIC),
        scope='C motor effort proxy, not calibrated grip force. Moving-window relative error includes tracking. First-zero transient includes physical friction and residual motion; zero native gains do not imply zero physical torque.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('trial', type=Path)
    parser.add_argument('audit', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = analyze(args.trial,args.audit)
    with args.output.open('x') as stream:
        json.dump(result,stream,indent=2,allow_nan=False)
    print(result['trial'], 'moving:', result['actual_moving_withdrawal_witness'],
          'before:', result['before'], '100ms:', result['release_stages']['0.1'])
    print('plateaus:', result['plateaus'])
