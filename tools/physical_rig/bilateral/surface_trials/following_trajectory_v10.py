"""Prospective continuous-path performance on a declared free-motion window.

No motor I/O, fitted origin, time shift or sample rejection. Accuracy is relative
to the input's declared stroke, not the observed stroke. This score alone proves
neither lightness nor complete usability. Legacy bin scores remain diagnostics.
"""
import json
from pathlib import Path

import numpy as np

from following_trajectory_v9 import _number, _series, _window

SPEC = json.loads(Path(__file__).with_name('usability_acceptance_v8.json').read_text())
POLICY = SPEC['free_motion']['evaluation']['prospective_continuous_trajectory']
POSITION_BIN = POLICY['position_bin_rad']
EPS = 1e-12


def evaluate(*, positions, origins, begin, end, direction, requested_stroke_rad,
             reference_verified=False, free_verified=False,
             protocol_verified=False, lifecycle_verified=False):
    """Use all original A/B knots, with exact time-weighted squared-error integral.

    The caller must independently verify original source coverage, lifecycle,
    free geometry and controller origins. An unverified origin cannot be made
    trustworthy by this numerical function; it is an explicit evidence gate.
    """
    if set(positions) != {'A', 'B'} or set(origins) != {'A', 'B'}:
        raise ValueError('Exactly original A/B series and independent origins required')
    flags = dict(reference=reference_verified, free=free_verified,
                 protocol=protocol_verified, lifecycle=lifecycle_verified)
    if any(type(x) is not bool for x in flags.values()):
        raise ValueError('Explicit boolean evidence flags required')
    begin, end = _number(begin), _number(end)
    if end <= begin or isinstance(direction, bool) or direction not in (-1, 1):
        raise ValueError('Increasing fixed window and explicit direction required')
    series = {a: _series(x) for a, x in positions.items()}
    origins = {a: _number(x) for a, x in origins.items()}
    result = dict(version='following_v10_continuous_path', window=[begin, end],
                  controller_origins=origins, evidence=flags,
                  requested_stroke_rad=None, limits_rad={}, metrics={}, checks={},
                  raw_window_coverage=False, complete_and_free=False,
                  declared_motion_completed=False, free_leg_qualified=False,
                  status='not_covered', all_original_knots_retained=True,
                  hardware_admission=False, full_usability_qualified=False,
                  lightness_qualified=False,
                  scope='Declared joint-path accuracy; not latency, constant-speed coverage, '
                        'calibrated hand effort, hardware admission or a complete trial.')
    if requested_stroke_rad is None:
        result['reason'] = 'Missing predeclared requested stroke'
        return result
    stroke = _number(requested_stroke_rad)
    if stroke <= 0:
        raise ValueError('Positive predeclared requested stroke required')
    result['requested_stroke_rad'] = stroke
    limits = {name: max(p['native_bin_floor'] * POSITION_BIN,
                       p['requested_stroke_fraction'] * stroke)
              for name, p in POLICY.items() if isinstance(p, dict)
              and 'requested_stroke_fraction' in p}
    result['limits_rad'] = limits
    window = _window(series, origins, begin, end)
    if window is None:
        result['reason'] = 'Original observations do not cover the fixed window below20ms gaps'
        return result
    t, q = window
    error = q['A'] - q['B']
    # Integral of a linear segment squared: dt*(e0²+e0*e1+e1²)/3.
    integral = float(np.sum(np.diff(t) *
                           (error[:-1]**2 + error[:-1]*error[1:] + error[1:]**2) / 3))
    directed_b = direction * q['B']
    da = direction * float(q['A'][-1]-q['A'][0])
    db = direction * float(q['B'][-1]-q['B'][0])
    ratio = db / da if da > 0 else None
    metrics = dict(maximum_absolute_error=float(np.max(np.abs(error))),
                   time_weighted_RMS_error=math_sqrt_nonnegative(integral / (end-begin)),
                   final_absolute_error=abs(float(error[-1])),
                   maximum_backward_departure_B=float(np.max(np.maximum.accumulate(directed_b)-directed_b)))
    checks = {name: value <= limits[name] + EPS for name, value in metrics.items()}
    completed = bool(POLICY['A_stroke_fraction'][0]*stroke-EPS <= da <=
                     POLICY['A_stroke_fraction'][1]*stroke+EPS)
    checks['net_progress'] = bool(ratio is not None and
        POLICY['net_B_A_progress_ratio'][0]-EPS <= ratio <=
        POLICY['net_B_A_progress_ratio'][1]+EPS)
    covered = all(flags.values())
    qualified = bool(covered and completed and all(checks.values()))
    result.update(raw_window_coverage=True, complete_and_free=covered,
                  declared_motion_completed=completed, free_leg_qualified=qualified,
                  status=('passed' if qualified else 'failed') if covered and completed else 'not_covered',
                  metrics=metrics, checks=checks, squared_error_integral_rad2_s=integral,
                  directed_A_stroke_rad=da, directed_B_stroke_rad=db,
                  net_progress_ratio=ratio, common_knots=len(t),
                  source_counts={a: len(x) for a, x in series.items()})
    return result


def math_sqrt_nonnegative(value):
    # Every segment integral is nonnegative; guard a malformed numerical result.
    if not np.isfinite(value) or value < 0:
        raise ValueError('Nonfinite or negative squared-error integral')
    return float(np.sqrt(value))
