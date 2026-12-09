"""Independent event extraction and convolution for saved mode23 observer rows.

This uses input B-position/common-time observations, not recorded helper state.
It constructs finite target intervals first, then evaluates their analytic
first-order response. It neither executes the controller nor commands hardware.
"""
import csv
import hashlib
import json
from pathlib import Path

import numpy as np


def ref(path):
    p = Path(path).resolve()
    return dict(path=str(p), sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def replay(path):
    rows = list(csv.DictReader(Path(path).open()))
    a = [r for r in rows if r['axis'] == '1']
    b = [r for r in rows if r['axis'] == '2']
    assert len(a) == len(b) > 15000
    for left, right in zip(a, b):
        for key in ('tick', 'raw_difference', 'selected_input_difference'):
            assert left[key] == right[key]
        assert left['other_fields_equal'] == right['other_fields_equal'] == '1'
        assert float(right['nominal_extra']) == 0.
    t = np.array([float(r['selected_input_difference']) for r in a])
    q = np.array([float(r['raw_difference']) for r in a])
    observed = np.array([float(r['nominal_extra']) for r in a])
    assert np.all(np.isfinite(t)) and np.all(np.isfinite(q))
    assert t[0] >= 0 and np.all(np.diff(t) >= 0) and max(np.diff(t)) <= .020 + 1e-12
    # Geometric event extraction is independent of the output filter state.
    anchor_t, anchor_q = t[0], q[0]
    events = []
    for i in range(1, len(t)):
        if t[i] == t[i-1]:
            assert q[i] == q[i-1]
            continue
        if t[i] - anchor_t > .300 + 1e-12:
            anchor_t, anchor_q = t[i], q[i]
        elif abs(q[i] - anchor_q) >= .002:
            sign = 1 if q[i] > anchor_q else -1
            events.append((float(t[i]), sign))
            anchor_t, anchor_q = t[i], q[i]
    # Each event's target lasts until its expiry or the next event. Treat these
    # rectangles as pairs of steps; same-time opposite steps cancel naturally.
    steps = []
    for i, (start, sign) in enumerate(events):
        end = min(start + .300, events[i+1][0]) if i+1 < len(events) else start + .300
        steps.extend(((start, sign * .06), (end, -sign * .06)))
    expected = np.zeros(len(t))
    for stamp, delta in steps:
        selected = t >= stamp
        expected[selected] += delta * (-np.expm1(-(t[selected] - stamp) / .030))
    error = float(max(abs(expected - observed)))
    assert error < 1e-12, error
    assert max(abs(observed)) <= .06
    return dict(rows_per_axis=len(a), event_count=len(events), events=events,
                max_error=error, maximum_abs_assist=float(max(abs(observed))),
                source=ref(path), script=ref(__file__),
                scope='Fixed direction+1 selected model. Legacy raw_difference is B position, '
                      'selected_input_difference is synchronized common timestamp. '
                      'Finite target rectangles analytically convolved with tau=.030. '
                      'No recorded helper state or output used to infer events.')


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    source = json.loads((args.directory/'RESULT.json').read_text())
    assert source['research_profile'] == 'offline_master_progress_hold_screen'
    result = []
    for row in source['rows']:
        item = replay(args.directory/row['name']/'trace.csv.power-control.csv')
        item['name'] = row['name']
        result.append(item)
        print(row['name'], item['event_count'], item['max_error'], flush=True)
    with (args.directory/'PROGRESS-REPLAY001.json').open('x') as stream:
        json.dump(dict(passed=True, rows=result, source=ref(args.directory/'RESULT.json'),
                       script=ref(__file__)), stream, indent=2, allow_nan=False)
