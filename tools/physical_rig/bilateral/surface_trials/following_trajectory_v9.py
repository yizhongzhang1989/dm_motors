"""Prospective following observation with recovery at native position resolution.

Retain the complete v7 result. An additional supported bin must remove a
resolved, pre-existing position error without a resolved crossing of the leader
or a new resolved departure. The existing two-code relative error uncertainty
applies to crossing as well as departure. This is bounded observed recovery,
not proof that the physical paths never cross. Verified controller origins fix the position reference.
All original sample knots are retained; no window selection or time alignment is
performed. This observer neither commands motors nor establishes hand effort.
"""
import math
from numbers import Real

import numpy as np

from following_trajectory_v7 import evaluate as evaluate_v7

POSITION_BIN = 25 / 65535
BIN_SECONDS = .1
MAX_GAP = .020
ERROR_SCALE = 2 * POSITION_BIN
EPS = 1e-12
DELTA_MATCH_EPS = 1e-10


def _number(value):
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
        raise ValueError('Finite numeric observation required')
    return float(value)


def _series(data):
    x = np.asarray(data, dtype=float)
    if (x.ndim != 2 or x.shape[1] != 2 or len(x) < 2 or
            not np.isfinite(x).all() or np.any(np.diff(x[:, 0]) <= 0)):
        raise ValueError('Finite strictly ordered original position observations required')
    return x


def _window(series, origins, lo, hi):
    parts = {}
    for axis, x in series.items():
        first = int(np.searchsorted(x[:, 0], lo, side='right')) - 1
        last = int(np.searchsorted(x[:, 0], hi, side='left'))
        if first < 0 or last >= len(x) or last <= first:
            return None
        part = x[first:last+1]
        if np.max(np.diff(part[:, 0])) >= MAX_GAP:
            return None
        parts[axis] = part
    # Every knot of both piecewise-linear paths participates in the error test.
    times = np.array(sorted({lo, hi} | {
        float(t) for x in parts.values() for t in x[:, 0] if lo < t < hi}))
    positions = {a:np.interp(times, x[:, 0], x[:, 1])-origins[a]
                 for a, x in parts.items()}
    return times, positions


def evaluate(bins, *, positions, origins, reference_verified, begin, end,
             direction, free_verified, requested_stroke_rad, requested_speed):
    """Score all predeclared bins; report the original v7 score separately.

    ``positions`` contains original A/B observations in the configured common
    coordinate direction. ``origins`` must be the independently verified active
    controller origins, never fitted per window or trial to improve a score.
    """
    if set(positions) != {'A', 'B'} or set(origins) != {'A', 'B'}:
        raise ValueError('Both original A/B series and controller origins required')
    begin, end = _number(begin), _number(end)
    requested_stroke_rad, requested_speed = (_number(requested_stroke_rad),
                                             _number(requested_speed))
    if isinstance(direction, bool) or direction not in (-1, 1):
        raise ValueError('Explicit travel direction required')
    series = {a:_series(x) for a, x in positions.items()}
    origins = {a:_number(x) for a, x in origins.items()}
    bins = list(bins)
    legacy = evaluate_v7(bins, begin=begin, end=end, direction=direction,
                         free_verified=free_verified is True,
                         requested_stroke_rad=requested_stroke_rad,
                         requested_speed=requested_speed,
                         bin_seconds=BIN_SECONDS, position_bin=POSITION_BIN)
    details = []
    supported = recovery_count = 0
    all_covered = True
    for index, row in enumerate(bins):
        detail = dict(index=index, completed=bool(row.get('completed', True)),
                      raw_covered=False, v7_response_supported=False,
                      position_error_recovery_supported=False, response_supported=False)
        if not detail['completed']:
            all_covered = False
            details.append(detail)
            continue
        window = _window(series, origins, row['begin'], row['end'])
        if window is None:
            all_covered = False
            details.append(detail)
            continue
        times, q = window
        da, db = q['A'][-1]-q['A'][0], q['B'][-1]-q['B'][0]
        if (abs(da-row['A_delta']) > DELTA_MATCH_EPS or
                abs(db-row['B_delta']) > DELTA_MATCH_EPS):
            raise ValueError('Frozen bin displacement differs from original position path')
        error = q['A'] - q['B']
        initial, final = float(error[0]), float(error[-1])
        sign = 1 if initial >= 0 else -1
        remaining = sign * error
        drawup = float(np.max(remaining - np.minimum.accumulate(remaining)))
        checks = dict(
            verified_reference=reference_verified is True,
            resolved_initial_error=abs(initial) > ERROR_SCALE + EPS,
            follower_initially_behind=direction*initial > ERROR_SCALE + EPS,
            follower_makes_resolved_progress=direction*db >= ERROR_SCALE-EPS,
            resolved_error_reduction=abs(initial)-abs(final) >= ERROR_SCALE-EPS,
            no_resolved_leader_crossing=float(np.min(remaining)) >= -ERROR_SCALE-EPS,
            no_resolved_departure=float(np.max(remaining)) <= abs(initial)+ERROR_SCALE+EPS,
            no_resolved_error_regrowth=drawup <= ERROR_SCALE+EPS,
            no_resolved_backward_B=direction*db >= -POSITION_BIN-EPS,
        )
        recovery = all(checks.values())
        original = legacy['details'][index]['response_supported']
        okay = original or recovery
        supported += int(okay)
        recovery_count += int(recovery and not original)
        detail.update(raw_covered=True, samples=len(times),
                      v7_response_supported=original,
                      position_error_recovery_supported=recovery,
                      response_supported=okay, recovery_checks=checks,
                      initial_error_rad=initial, final_error_rad=final,
                      minimum_signed_remaining_error_rad=float(np.min(remaining)),
                      maximum_error_regrowth_rad=drawup,
                      all_original_knots_retained=True)
        details.append(detail)
    count = legacy['total_bins']
    observed = bool(legacy['complete_and_free'] and all_covered and
                    reference_verified is True and free_verified is True)
    response_ok = (supported/count >= .9 and
                   legacy['resolved_reverse_bins']/count <= .01)
    ratio = legacy['net_progress_ratio']
    net_ok = ratio is not None and .5 <= ratio <= 1.5
    qualified = bool(observed and legacy['declared_motion_completed'] and
                     response_ok and net_ok)
    return dict(version='prospective_following_v9_native_resolution_recovery',
                legacy_v7=legacy, complete_and_free=observed,
                raw_window_coverage=all_covered,
                controller_reference_verified=reference_verified is True,
                response_supported_bins=supported, total_bins=count,
                recovery_only_bins=recovery_count,
                response_supported_fraction=supported/count,
                declared_motion_completed=legacy['declared_motion_completed'],
                net_progress_ratio=ratio,
                resolved_reverse_bins=legacy['resolved_reverse_bins'],
                free_leg_qualified=qualified,
                status=('passed' if qualified else 'failed') if observed and
                       legacy['declared_motion_completed'] else 'not_covered',
                details=details, hardware_admission=False,
                lightness_qualified=False, full_usability_qualified=False,
                scope='Prospective native-coordinate trajectory observation, including '
                      'bounded observed recovery at native position resolution, not proof '
                      'of no physical crossing. Original '
                      'v7/v8 and constant-speed scores remain separate and unchanged. '
                      'No calibrated output precision or hand-effort qualification.')
