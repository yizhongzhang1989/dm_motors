"""Analyze an audited lower-contact cycle; never sends motor commands.

Mapped encoder proximity and reported motor torque are separate observations.
Neither is an independent measurement of surface force or material stiffness.
"""
import argparse
import csv
import importlib.util
import json
from pathlib import Path

import numpy as np

from large_release_measure import checked_json
from measure import BIN, LOWER, ref
from moving_windows import METRIC, METRIC_SHA


def sustained_time(t, condition, duration):
    count = round(duration * 500)
    starts = np.flatnonzero(np.convolve(condition.astype(int), np.ones(count, dtype=int), 'valid') == count)
    return float(t[starts[0]]) if len(starts) else None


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
    assert checked_json(config['monitor_config'])['limits'] == dict(speed=.5, travel=.05, torque=.8)
    selected = checked_json(config['model_selection'])
    assert selected['plan'] == ref(trial/'C-plan.csv') or selected['plan']['sha256'] == ref(trial/'C-plan.csv')['sha256']
    with (trial/'C-plan.csv').open() as stream:
        plan = list(csv.DictReader(stream))
    assert len(plan) == 13001
    anchor = float(plan[0]['position'])
    for i, row in enumerate(plan):
        assert float(row['time']) == i/500 and int(row['axis']) == 3
        assert float(row['position']) == anchor and float(row['velocity']) == 0
        assert float(row['kp']) == (82+.5)*500/4095 and float(row['kd']) == (32+.5)*5/4095
        assert abs(float(row['torque'])) <= .75
    start = monitor['C26']['plan_started']
    zero = audit['C_zero_FD']['first_raw_zero']
    assert zero == monitor['C26']['first_raw_zero'] and 26 <= zero-start < 26.09
    assert monitor['stop_requested'] >= zero+5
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

    t = np.arange(13000)/500
    data = interpolate(start+t)
    gap = data[2][0]-LOWER
    near = sustained_time(t, (t >= 1) & (t < 8) & (gap <= BIN), .05)
    leave = sustained_time(t, (t >= 8) & (gap > 2*BIN), .1) if near is not None else None
    phases = {}
    for label, lo, hi in (('load_hold', 7.5, 8), ('reverse_hold', 20.5, 21), ('return_end', 25.5, 26)):
        mask = (t >= lo) & (t < hi)
        phases[label] = dict(B_gap_median_mrad=float(np.median(gap[mask])*1000),
            reported_torque_median_Nm={a: float(np.median(v[2, mask])) for a, v in data.items()},
            reported_torque_p95_abs_Nm={a: float(np.percentile(abs(v[2, mask]), 95)) for a, v in data.items()})
    assert ref(METRIC)['sha256'] == METRIC_SHA
    spec = importlib.util.spec_from_file_location('frozen_contact_metric', METRIC)
    metric = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(metric)
    rtime = np.arange(-100, 2501)/500
    release = interpolate(zero+rtime)
    rel = release[1][0]-release[2][0]
    stages = {}
    for duration in (.1, .5, 1., 5.):
        mask = (rtime >= 0) & (rtime <= duration)
        stages[str(duration)] = dict(
            delta_q_mrad={a: float((v[0, mask][-1]-v[0, 100])*1000) for a, v in release.items()},
            relative_max_change_mrad=float(np.max(abs(rel[mask]-rel[100]))*1000))
    before = dict(delta_q_last_200ms_mrad={a: float((v[0, 100]-v[0, 0])*1000) for a, v in release.items()},
        median_velocity_last_20ms_rad_s={a: float(np.median(v[1, 90:100])) for a, v in release.items()})
    return dict(trial=trial.name, params=parent['actual_parameters'], zero_origin=zero,
        mapped_proximity=dict(first_within_one_bin_for_50ms_s=near,
            first_above_two_bins_for_100ms_after_reversal_s=leave,
            minimum_gap_mrad=float(np.min(gap)*1000), end_gap_mrad=float(gap[-1]*1000)),
        phases=phases, before=before, release_stages=stages,
        first_zero_5s_relative=metric.metric(rel[100:2600]), support=support,
        sources={name: ref(trial/name) for name in used}, audit=ref(audit_path),
        analyzer=ref(__file__), metric=ref(METRIC),
        scope='Encoder proximity uses a previously mapped endpoint and includes compliance, friction and quantization. Reported torque is motor torque, not calibrated surface force. No usability pass is inferred from protocol completion.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('trial', type=Path)
    parser.add_argument('audit', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = analyze(args.trial, args.audit)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    print(result['mapped_proximity'], result['first_zero_5s_relative'])
