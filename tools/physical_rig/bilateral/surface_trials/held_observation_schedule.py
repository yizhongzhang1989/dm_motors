"""Prospective held-observation timing and raw terminal continuity evidence.

Active output queries retire with their source. Keep a complete three-second
output observation window inside the constant-input interval, with the original
20 ms observation allowance before the source endpoint. Separately check native
ABC continuity through actual input removal. This is not hardware admission and
does not replace the original held-contact or release assessors.
"""
import math
from numbers import Real

import numpy as np

HOLD_SECONDS = 3.0
OBSERVATION_GAP = 0.020
ZERO_DEADLINE = 0.004
NATIVE_RANGE = 2 * 25 / 65535


def _number(value):
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
        raise ValueError('Finite numeric time required')
    return float(value)


def schedule(*, source_end, constant_start):
    """Derive one window from source timing, without examining recorded scores."""
    source_end, constant_start = _number(source_end), _number(constant_start)
    end = source_end - OBSERVATION_GAP
    begin = end - HOLD_SECONDS
    if (constant_start < 0 or begin < constant_start or
            end >= source_end or end - begin != HOLD_SECONDS):
        raise ValueError('A complete constant-input hold plus observation reserve is required')
    return dict(window=[begin, end], duration=HOLD_SECONDS,
                source_end=source_end, constant_start=constant_start,
                observation_reserve=OBSERVATION_GAP,
                terminal_native_bridge_required=True,
                contact_proven=False, hardware_admission=False)


def assess_terminal_bridge(native_positions, *, scheduled_end, first_zero,
                           held_command_verified):
    """Require original native ABC samples across the final observation reserve.

    The source plan and actual wire audit must separately verify that its held
    command continues to the scheduled endpoint. The actual first zero must meet
    the existing 4 ms endpoint limit. Include both bracketing raw samples in the
    native range check; do not synthesize samples or drop extrema.
    """
    scheduled_end, first_zero = _number(scheduled_end), _number(first_zero)
    if not isinstance(native_positions, dict) or set(native_positions) != set('ABC'):
        raise ValueError('Separate original ABC native position series required')
    begin = scheduled_end - OBSERVATION_GAP
    if begin < 0 or begin >= scheduled_end:
        raise ValueError('Representable positive endpoint and observation reserve required')
    checks = dict(held_command=held_command_verified is True,
                  actual_zero_deadline=0 <= first_zero-scheduled_end <= ZERO_DEADLINE)
    axes = {}
    for axis, data in native_positions.items():
        x = np.asarray(data, dtype=float)
        result = dict(covered=False, stationary=False)
        if (x.ndim != 2 or x.shape[1] != 2 or len(x) < 2 or
                not np.isfinite(x).all() or np.any(np.diff(x[:, 0]) <= 0)):
            result['reason'] = 'Finite strictly ordered original samples required'
        elif not checks['actual_zero_deadline']:
            result['reason'] = 'Actual input removal outside original endpoint deadline'
        else:
            left = int(np.searchsorted(x[:, 0], begin, side='right')) - 1
            right = int(np.searchsorted(x[:, 0], first_zero, side='left'))
            if left < 0 or right >= len(x) or right <= left:
                result['reason'] = 'Complete raw left and right brackets required'
            else:
                part = x[left:right+1]
                gap = float(np.max(np.diff(part[:, 0])))
                span = float(np.ptp(part[:, 1]))
                result.update(covered=gap < OBSERVATION_GAP,
                              stationary=span <= NATIVE_RANGE + 1e-12,
                              samples=len(part), left=float(part[0, 0]),
                              right=float(part[-1, 0]), maximum_gap=gap,
                              range_rad=span, all_bracketing_extrema_retained=True)
        axes[axis] = result
        checks[axis+'_coverage'] = result['covered']
        checks[axis+'_stationary'] = result['stationary']
    return dict(passed=all(checks.values()), checks=checks, axes=axes,
                window=[begin, first_zero], native_range_limit_rad=NATIVE_RANGE,
                maximum_gap_s=OBSERVATION_GAP, source_zero_deadline_s=ZERO_DEADLINE,
                hardware_admission=False, contact_proven=False,
                output_precision_after_last_sample_proven=False)
