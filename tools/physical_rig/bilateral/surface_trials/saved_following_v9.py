"""Read-only adapter for an independently audited physical recording.

No origin fitting, time alignment, sample rejection, extrapolation or motor I/O.
The caller must verify the complete recording against raw wire evidence and use
the existing replay lifecycle validator before supplying its fixed origins.
"""
import math
from numbers import Real

import numpy as np

from following_trajectory_v9 import evaluate, _window, _series, BIN_SECONDS
from following_trajectory_v8 import evaluate as evaluate_v8


def finite(x):
    if isinstance(x, bool) or not isinstance(x, Real) or not math.isfinite(x):
        raise ValueError('Finite numeric observation required')
    return float(x)


def assess(feedback, controller_states, *, lifecycle_origins, protocol_verified,
           lifecycle_verified, expected_source, go, begin, end, direction,
           free_verified, requested_stroke_rad, requested_speed):
    if protocol_verified is not True or lifecycle_verified is not True:
        raise ValueError('Independent raw protocol and lifecycle proof required')
    if not isinstance(expected_source, str) or not expected_source:
        raise ValueError('Actual controller source required')
    go, begin, end = map(finite, (go, begin, end))
    count = round((end-begin)/BIN_SECONDS)
    if count <= 0 or abs(end-begin-count*BIN_SECONDS) > 1e-8:
        raise ValueError('Complete predeclared100ms bins required')
    if len(lifecycle_origins) != 2:
        raise ValueError('Two verified fixed controller origins required')
    origins = dict(zip('AB', map(finite, lifecycle_origins)))
    states = [x for x in controller_states
              if x.get('controller_source') == expected_source and x.get('phase') == 3]
    if not states:
        raise ValueError('Actual active controller observations required')
    for row in states:
        if (row['direction'] != 1 or isinstance(row['direction'], bool) or
                finite(row['origin_a']) != origins['A'] or
                finite(row['origin_b']) != origins['B']):
            raise ValueError('Fixed original controller coordinates changed')
    stamps = [finite(x['host_time']) for x in states]
    if any(b <= a for a, b in zip(stamps, stamps[1:])):
        raise ValueError('Controller observations must remain ordered')
    if stamps[0] > go+begin or stamps[-1] < go+end:
        raise ValueError('Lifecycle does not span the declared observation')
    positions = {}
    for axis, name in [(1, 'A'), (2, 'B')]:
        rows = [x for x in feedback if x.get('axis') == axis]
        if not rows or any(x.get('absolute_position_valid') is not True for x in rows):
            raise ValueError('Original valid absolute native-coordinate observations required')
        counts = [finite(x['feedback_count']) for x in rows]
        if any(b <= a for a, b in zip(counts, counts[1:])):
            raise ValueError('Original feedback sequence must increase without sorting')
        positions[name] = _series([[finite(x['receive_time']), finite(x['position'])]
                                  for x in rows])
    bins = []
    for i in range(count):
        lo, hi = go+begin+i*BIN_SECONDS, go+begin+(i+1)*BIN_SECONDS
        window = _window(positions, origins, lo, hi)
        row = dict(begin=lo, end=hi, completed=window is not None)
        if window is not None:
            _, q = window
            row.update(A_delta=float(q['A'][-1]-q['A'][0]),
                       B_delta=float(q['B'][-1]-q['B'][0]))
        bins.append(row)
    arguments = dict(positions=positions, origins=origins,
                     reference_verified=True, begin=go+begin, end=go+end,
                     direction=direction, free_verified=free_verified,
                     requested_stroke_rad=requested_stroke_rad,
                     requested_speed=requested_speed)
    result = evaluate(bins, **arguments)
    legacy_v8 = evaluate_v8(bins, **arguments)
    return dict(window=[begin, end], go=go, bins=bins, score=result,
                scores={"v7":result["legacy_v7"], "v8":legacy_v8, "v9":result},
                controller_source=expected_source, controller_origins=origins,
                original_feedback_counts={a:len(x) for a, x in positions.items()},
                hardware_admission=False, full_usability_qualified=False)
