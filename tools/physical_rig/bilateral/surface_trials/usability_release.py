"""Offline, phase-specific release assessment after the 2026-11-27 goal audit.

Caller verifies provenance, actual input removal and continuous active A/B.
This evaluates recovery, not hardware safety, force calibration or the goal.
Historical whole-window ripple scores are not modified or used as a veto.
"""
import json
from pathlib import Path

import numpy as np

from release_recovery import describe

SPEC = json.loads(Path(__file__).with_name('usability_acceptance.json').read_text())
CRITERIA = SPEC['normal_release']


def assess(time, positions, *, evidence_verified=False, input_removed=False,
           bilateral_active=False, master_unclamped=False,
           release_kind='moving', motion_verified=False):
    """Use synchronized, covered A/B positions relative to actual input removal.

    Times must cover exactly the five-second window; interpolation and original
    source gaps must have been checked by the caller, before making this grid.
    Retain every original position sample timestamp in the common grid so
    resampling cannot attenuate narrow observed excursions or their extrema.
    The returned qualification is only for this release, never overall usability.
    C position is deliberately not a performance signal at the operator ports.
    """
    if release_kind not in ('moving', 'held_contact'):
        raise ValueError('Unknown release kind')
    flags = (evidence_verified, input_removed, bilateral_active,
             master_unclamped, motion_verified)
    if any(type(v) is not bool for v in flags):
        raise ValueError('Evidence flags must be explicit booleans')
    if set(positions) != {'A', 'B'}:
        raise ValueError('Exactly A and B position streams required')
    t = np.asarray(time, dtype=float)
    if (t.ndim != 1 or len(t) < 3 or not np.all(np.isfinite(t))
            or abs(t[0]) > 1e-9
            or abs(t[-1] - CRITERIA['observation_s']) > 1e-9
            or np.any(np.diff(t) <= 0)
            or np.max(np.diff(t)) > CRITERIA['source_coverage_gap_limit_s']):
        raise ValueError('Full finite, increasing five-second coverage required')
    q = {k: np.asarray(v, dtype=float) for k, v in positions.items()}
    if any(v.shape != t.shape or not np.all(np.isfinite(v)) for v in q.values()):
        raise ValueError('Finite position arrays matching time required')
    # Subtract each coordinate origin before differencing large multi-turn q.
    q = {k: v - v[0] for k, v in q.items()}
    q['relative'] = q['A'] - q['B']
    quantum = CRITERIA['position_bin_rad']
    epsilon = CRITERIA['comparison_epsilon_rad']
    band = CRITERIA['settling_band_bins'] * quantum
    recovery = {}
    for name, values in q.items():
        r = describe(t, values,
                     band_rad=band + epsilon,
                     tail_s=CRITERIA['terminal_window_s'])
        r['settling_band_rad'] = band
        r['arithmetic_comparison_epsilon_rad'] = epsilon
        limit = max(CRITERIA['overshoot_floor_bins'] * quantum,
                    CRITERIA['overshoot_fraction_of_net_recovery']
                    * abs(r['terminal_displacement_rad']))
        checks = dict(
            settling=r['settling_time_with_terminal_dwell_s'] is not None
            and r['settling_time_with_terminal_dwell_s'] <= CRITERIA['settling_time_limit_s'],
            dwell=r['observed_terminal_dwell_s'] >= CRITERIA['minimum_terminal_dwell_s'],
            terminal_range=r['terminal_range_rad'] <= CRITERIA['terminal_range_bins'] * quantum + epsilon,
            median_drift=abs(r['terminal_median_drift_rad']) <= CRITERIA['terminal_median_drift_bins'] * quantum + epsilon,
            overshoot=r['overshoot_beyond_terminal_rad'] <= limit + epsilon)
        recovery[name] = dict(metrics=r, checks=checks,
                              overshoot_limit_rad=limit, passed=all(checks.values()))
    evidence = dict(provenance=evidence_verified, input_removed=input_removed,
                    bilateral_active=bilateral_active, master_unclamped=master_unclamped,
                    motion=motion_verified if release_kind == 'moving' else True)
    eligible = all(evidence.values())
    numerical = all(v['passed'] for v in recovery.values())
    return dict(revision=SPEC['revision'], release_kind=release_kind,
                evidence=evidence, eligible=eligible, recovery=recovery,
                recovery_numerically_passed=numerical,
                status=('passed' if numerical else 'failed') if eligible else 'ineligible',
                full_window_peak_to_peak_is_acceptance_gate=False,
                hardware_admission=False, goal_complete=False)
