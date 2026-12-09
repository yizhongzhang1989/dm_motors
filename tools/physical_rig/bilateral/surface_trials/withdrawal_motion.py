"""Resolve motion immediately BEFORE a saved withdrawal; no hardware I/O.

A net displacement over 200 ms may hide a final stick phase. This supplement
keeps that earlier metric intact and checks actual pre-zero packets over
20/50/100/200 ms. It does not reinterpret protocol completion or release scores.
"""
import argparse
import json
from pathlib import Path

from large_release_measure import checked_json, ref

POSITION_BIN = 25/65535


def analyze(measurement):
    data = checked_json(ref(measurement))
    audit = checked_json(data['audit'])
    assert audit['completed'] and audit['finite_protocol_qualified']
    manifest = checked_json(audit['input_manifest'])
    feedback = data['sources']['data/feedback.jsonl']
    assert manifest['files']['data/feedback.jsonl'] == feedback == ref(feedback['path'])
    zero = data['zero_origin']
    assert zero == audit['C_zero_FD']['first_raw_zero']
    samples = {a: [] for a in (1, 2, 3)}
    for row in map(json.loads, Path(feedback['path']).open()):
        if zero-.22 < row['receive_time'] < zero:
            samples[row['axis']].append(row)
    windows = {}
    for duration in (.02, .05, .1, .2):
        axes = {}
        for axis, rows in samples.items():
            selected = [r for r in rows if zero-duration <= r['receive_time']]
            assert len(selected) >= 5 and zero-selected[-1]['receive_time'] < .02
            assert selected[0]['receive_time'] < zero-duration+.02
            assert all(0 < b['receive_time']-a['receive_time'] < .02 and
                       b['feedback_count'] == a['feedback_count']+1
                       for a, b in zip(selected, selected[1:]))
            q = [r['position'] for r in selected]
            span, delta = max(q)-min(q), q[-1]-q[0]
            axes[str(axis)] = dict(samples=len(selected), span_mrad=span*1000,
                delta_mrad=delta*1000, last_sample_age_ms=(zero-selected[-1]['receive_time'])*1000,
                motion_resolved=span >= POSITION_BIN-1e-8,
                net_motion_resolved=abs(delta) >= POSITION_BIN-1e-8)
        windows[str(duration)] = axes
    return dict(trial=data['trial'], measurement=ref(measurement),
        analysis=ref(__file__), windows=windows,
        all_axes_net_motion_final20ms=all(v['net_motion_resolved'] for v in windows['0.02'].values()),
        all_axes_no_resolved_motion_final50ms=all(not v['motion_resolved'] for v in windows['0.05'].values()),
        scope='Actual packets strictly before first raw zero; no post-withdrawal interpolation. Resolution is one native position bin. No resolved movement is not proof of exactly zero physical speed.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('measurement', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = analyze(args.measurement)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    print(result['trial'], 'net motion in final20ms:', result['all_axes_net_motion_final20ms'],
          'no resolved motion in final50ms:', result['all_axes_no_resolved_motion_final50ms'])
