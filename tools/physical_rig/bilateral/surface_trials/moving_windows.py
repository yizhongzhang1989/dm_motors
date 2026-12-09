"""Saved-data-only ripple and tracking checks during the actual moving interval."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path

import numpy as np
from measure import ref

METRIC = Path('/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/vibration-protocol/frozen-analysis-method-v1/score_plateau.py')
METRIC_SHA = '1b036dfd3bae76766df9711342936123854eeb1b14235e0519b0178cfd0dc7e6'


def load(trial):
    parent = json.loads((trial/'result.json').read_text())
    monitor = json.loads((trial/'monitor-result.json').read_text())
    assert parent['execution_complete'] and parent['parent_stop_confirmed']
    assert monitor['success'] and monitor['stop_confirmed']
    start = monitor['C26']['plan_started']
    rows = {a: [] for a in (1, 2, 3)}
    for row in map(json.loads, (trial/'data/feedback.jsonl').open()):
        t = row['receive_time'] - start
        if -.03 < t < 26.03:
            rows[row['axis']].append((t, row['position'], row['torque'], row['feedback_count']))
    grid = np.arange(13000) / 500.
    q, torque, support = {}, {}, {}
    for a, samples in rows.items():
        t, angle, effort, count = np.asarray(samples).T
        assert np.all(np.diff(t) > 0) and np.all(np.diff(count) == 1)
        assert t[0] <= grid[0] and t[-1] >= grid[-1] and np.max(np.diff(t)) < .02
        q[a] = np.interp(grid, t, angle)
        torque[a] = np.interp(grid, t, effort)
        support[a] = dict(samples=len(t),max_gap_s=float(np.max(np.diff(t))))
    return parent, grid, q, torque, support


def analyze(trial, frequency):
    assert frequency in (.1, .5)
    from stroke_effort import score
    score(trial, frequency=frequency)  # Reject any mismatch with the actual saved waveform.
    assert hashlib.sha256(METRIC.read_bytes()).hexdigest() == METRIC_SHA
    spec = importlib.util.spec_from_file_location('frozen_ripple', METRIC)
    metric = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(metric)
    parent, t, q, torque, support = load(trial)
    cfg = parent['actual_parameters']
    windows = []
    for start in range(2, 16):
        mask = (t >= start) & (t < start + 5)
        assert np.count_nonzero(mask) == 2500
        signals = {'A':q[1][mask], 'B':q[2][mask], 'relative':q[1][mask]-q[2][mask]}
        values = {key:metric.metric(value) for key,value in signals.items()}
        # Peak-to-peak of A/B includes the intentional stroke; report it without
        # applying the stationary ripple threshold to those two moving signals.
        windows.append(dict(start_s=start,metrics=values))
    mask = (t >= 3) & (t < 19)  # Eight complete cycles for the 0.5 Hz experiment.
    tracking = None
    if frequency == .5:
        phasor = np.exp(-2j*np.pi*frequency*t[mask])
        amplitude = {a:2*np.mean((q[a][mask]-np.mean(q[a][mask]))*phasor) for a in q}
        if abs(amplitude[1]) > 25./65535 and abs(amplitude[3]) > 25./65535:
            tracking = dict(B_over_A_amplitude=float(abs(amplitude[2]/amplitude[1])),
                        B_relative_A_phase_deg=float(np.angle(amplitude[2]/amplitude[1],deg=True)),
                        A_over_C_amplitude=float(abs(amplitude[1]/amplitude[3])))
    return dict(trial=trial.name,K=cfg['stiffness'],B=cfg['local_damping'],D=cfg['coupling_damping'],
                frequency_hz=frequency,tracking=tracking,support=support,windows=windows,
                worst_relative_rms_3_80_mrad=max(w['metrics']['relative']['rms_3_80']*1000 for w in windows),
                worst_relative_pp_mrad=max(w['metrics']['relative']['peak_to_peak']*1000 for w in windows),
                sources={name:ref(trial/name) for name in ('result.json','monitor-result.json','data/feedback.jsonl')},
                metric=ref(METRIC),scope='Moving windows include stick-slip and waveform harmonics. No force-sensor or hand-feel inference; full CAN audit is a separate required result.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('trials',nargs='+',type=Path)
    parser.add_argument('--frequency',type=float,choices=(.1,.5),required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    results = [analyze(p,args.frequency) for p in args.trials]
    with args.output.open('x') as stream:
        json.dump(dict(results=results,analyzer=ref(__file__)),stream,indent=2,allow_nan=False)
    for r in results:
        print(r['trial'],r['worst_relative_rms_3_80_mrad'],r['worst_relative_pp_mrad'],r['tracking'])
