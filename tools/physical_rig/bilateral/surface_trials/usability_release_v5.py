"""Prospective recovery-interval excursion assessment; saved data only.

Keep the original report alongside this result. Numeric limits, coverage,
settling, dwell, terminal range, drift and evidence requirements are unchanged.
The final median is an observed endpoint, never a commanded equilibrium.
"""
import copy
import json
from pathlib import Path

import numpy as np

from usability_release import assess as native_assess
from output_release_observability import assess as output_assess

SPEC = json.loads(Path(__file__).with_name('usability_acceptance_v5.json').read_text())


def assess(time, positions, *, observation='native', **evidence):
    if observation not in ('native', 'output81'):
        raise ValueError('Native or output81 observation required')
    original = (native_assess if observation == 'native' else output_assess)(
        time, positions, **evidence)
    result = copy.deepcopy(original)
    q = {a: np.asarray(v, dtype=float) - float(v[0])
         for a, v in positions.items()}
    q['relative'] = q['A'] - q['B']
    epsilon = SPEC['normal_release']['comparison_epsilon_rad']
    for axis, values in q.items():
        row = result['recovery'][axis]
        final = row['metrics']['terminal_displacement_rad']
        lower, upper = min(0., final), max(0., final)
        excursion = float(max(0., np.max(values) - upper,
                              lower - np.min(values)))
        row['metrics']['observed_recovery_interval_rad'] = [lower, upper]
        row['metrics']['maximum_excursion_outside_recovery_interval_rad'] = excursion
        # Score both ends for every direction. No direction decision at the
        # settling-band boundary; large initial reversal cannot be hidden.
        del row['checks']['overshoot']
        row['checks']['recovery_interval_excursion'] = (
            excursion <= row['overshoot_limit_rad'] + epsilon)
        row['passed'] = all(row['checks'].values())
    numerical = all(row['passed'] for row in result['recovery'].values())
    result.update(revision=SPEC['revision'], observation=observation,
                  legacy_original=original,
                  recovery_numerically_passed=numerical,
                  status=('passed' if numerical else 'failed')
                  if result['eligible'] else 'ineligible',
                  prospective_validation_required=True,
                  hardware_admission=False, goal_complete=False)
    return result
