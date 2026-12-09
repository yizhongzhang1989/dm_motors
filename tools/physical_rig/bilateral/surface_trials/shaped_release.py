"""Prospective 12-second release assessment; no controller or hardware I/O.

The caller independently verifies both physical origins, every raw channel's
coverage, active A/B and actual input removal. Original first-five-second v6
assessment remains a separate caller obligation; this function does not replace
or relabel any historical score.
"""
import json
from pathlib import Path
import numpy as np
from release_recovery import describe

SPEC = json.loads(Path(__file__).with_name('shaped_release_limits.json').read_text())
VERSION = SPEC['revision']


def settling_deadline(stiffness):
    if type(stiffness) not in (int, float) or not np.isfinite(stiffness) or not 20 <= stiffness <= 1000:
        raise ValueError('Finite nominal stiffness20..1000 required')
    return 4 * (.5 + max(0., stiffness - 500) / 500)


def assess(time, positions, *, stiffness, observation='native',
           evidence_verified=False, input_removed=False, bilateral_active=False,
           master_unclamped=False, held_contact_verified=False,
           loaded_until_removal_verified=False):
    deadline = settling_deadline(stiffness)
    flags = dict(provenance=evidence_verified, input_removed=input_removed,
                 bilateral_active=bilateral_active, master_unclamped=master_unclamped,
                 held_contact=held_contact_verified,
                 loaded_until_actual_removal=loaded_until_removal_verified)
    if any(type(v) is not bool for v in flags.values()):
        raise ValueError('Explicit boolean physical evidence required')
    if observation not in ('native', 'output81') or set(positions) != {'A', 'B'}:
        raise ValueError('Native/output81 and exactly A/B channels required')
    t = np.asarray(time, dtype=float)
    if (t.ndim != 1 or len(t) < 3 or not np.all(np.isfinite(t)) or
            abs(t[0]) > 1e-9 or abs(t[-1] - SPEC['observation_s']) > 1e-9 or
            np.any(np.diff(t) <= 0) or np.max(np.diff(t)) > SPEC['maximum_gap_s']):
        raise ValueError('Full finite increasing12s coverage with gaps<=20ms required')
    q = {a: np.asarray(v, dtype=float) for a, v in positions.items()}
    if any(v.shape != t.shape or not np.all(np.isfinite(v)) for v in q.values()):
        raise ValueError('Finite position arrays matching time required')
    q = {a: v-v[0] for a, v in q.items()}
    q['relative'] = q['A'] - q['B']
    eps = SPEC['comparison_epsilon_rad']
    recovery = {}
    for axis, values in q.items():
        limits = SPEC['output_limits'][axis] if observation == 'output81' else SPEC['native_limits']
        r = describe(t, values, band_rad=limits['band_rad'] + eps,
                     tail_s=SPEC['terminal_window_s'])
        r['settling_band_rad'] = limits['band_rad']
        r['arithmetic_comparison_epsilon_rad'] = eps
        final = r['terminal_displacement_rad']
        lower, upper = min(0., final), max(0., final)
        excursion = float(max(0., np.max(values)-upper, lower-np.min(values)))
        excursion_limit = max(limits['overshoot_floor_rad'],
                              SPEC['overshoot_fraction_of_net_recovery'] * abs(final))
        r.update(observed_recovery_interval_rad=[lower, upper],
                 maximum_excursion_outside_recovery_interval_rad=excursion)
        checks = dict(
            settling=r['settling_time_with_terminal_dwell_s'] is not None and
                     r['settling_time_with_terminal_dwell_s'] <= deadline,
            dwell=r['observed_terminal_dwell_s'] >= SPEC['minimum_terminal_dwell_s'],
            terminal_range=r['terminal_range_rad'] <= limits['terminal_range_rad'] + eps,
            median_drift=abs(r['terminal_median_drift_rad']) <= limits['median_drift_rad'] + eps,
            recovery_interval_excursion=excursion <= excursion_limit + eps)
        if observation == 'output81' and axis == 'A':
            blocks = []
            for index in range(10):
                lo, hi = 7. + index*.5, 7.5 + index*.5
                selected = values[(t >= lo) & (t < hi)]
                if not len(selected):
                    raise ValueError('Missing fixed quiet-tail halfsecond block')
                blocks.append(dict(window=[lo, hi], samples=len(selected),
                                   median_rad=float(np.median(selected))))
            span = float(np.ptp([b['median_rad'] for b in blocks]))
            r.update(settled_halfsecond_blocks=blocks,
                     settled_halfsecond_median_range_rad=span)
            checks['settled_median_range'] = span <= SPEC['output_A_median_span_rad'] + eps
        recovery[axis] = dict(metrics=r, limits=limits, checks=checks,
                              overshoot_limit_rad=excursion_limit,
                              passed=all(checks.values()))
    numerical = all(v['passed'] for v in recovery.values())
    eligible = all(flags.values())
    return dict(revision=VERSION, release_kind='held_contact', observation=observation,
                stiffness=stiffness, settling_deadline_s=deadline,
                observation_s=SPEC['observation_s'], evidence=flags, eligible=eligible,
                recovery=recovery, recovery_numerically_passed=numerical,
                status=('passed' if numerical else 'failed') if eligible else 'ineligible',
                legacy_first_five_seconds_required_separately=True,
                historical_qualification_credit=False, physical_precision_qualified=False,
                full_usability_qualified=False, hardware_admission=False, goal_complete=False)
