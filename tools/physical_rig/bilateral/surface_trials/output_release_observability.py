"""Prospective output81 engineering observation criteria, not calibration.

The original native/strict numerical report is retained verbatim. Raw output
samples must still be preserved in the common grid by the caller. A passed
observation does not prove physical precision below the sensor's granularity.
"""
import json
from pathlib import Path

import numpy as np

from usability_release import assess as strict_assess
from release_recovery import describe

SPEC = json.loads(Path(__file__).with_name('usability_acceptance_v3.json').read_text())
OUTPUT = SPEC['output_release_observation']


def assess(time, positions, **evidence):
    strict = strict_assess(time, positions, **evidence)
    t = np.asarray(time, dtype=float)
    q = {a: np.asarray(v, dtype=float)-float(v[0]) for a,v in positions.items()}
    q['relative'] = q['A']-q['B']
    eps = SPEC['normal_release']['comparison_epsilon_rad']
    recovery = {}
    for axis, values in q.items():
        limits = OUTPUT['signal_limits'][axis]
        r = describe(t, values, band_rad=limits['band_rad']+eps,
                     tail_s=SPEC['normal_release']['terminal_window_s'])
        overshoot = max(limits['overshoot_floor_rad'],
                        SPEC['normal_release']['overshoot_fraction_of_net_recovery']
                        * abs(r['terminal_displacement_rad']))
        checks = dict(settling=r['settling_time_with_terminal_dwell_s'] is not None
                          and r['settling_time_with_terminal_dwell_s'] <= .5,
                      dwell=r['observed_terminal_dwell_s'] >= 4.5,
                      terminal_range=r['terminal_range_rad'] <= limits['terminal_range_rad']+eps,
                      median_drift=abs(r['terminal_median_drift_rad']) <= limits['median_drift_rad']+eps,
                      overshoot=r['overshoot_beyond_terminal_rad'] <= overshoot+eps)
        recovery[axis] = dict(metrics=r, limits=limits, checks=checks,
                              overshoot_limit_rad=overshoot, passed=all(checks.values()))
    numerical = all(r['passed'] for r in recovery.values())
    return dict(revision=SPEC['revision'], strict_original=strict,
                eligible=strict['eligible'], recovery=recovery,
                status=('passed' if numerical else 'failed') if strict['eligible'] else 'ineligible',
                scope=OUTPUT['scope'], physical_sub_milliradian_precision_qualified=False,
                hardware_admission=False, goal_complete=False)
