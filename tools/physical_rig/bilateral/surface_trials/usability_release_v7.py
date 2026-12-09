"""Prospective native release excursion relative to predeclared task stroke.

Delegate unchanged coverage, eligibility, settling, dwell, stationary tail and
independent output-observation logic to v6. Keep its full result as diagnostics.
No inference of stroke from the release being scored, and no hardware I/O.
"""
import copy
import json
import math
from numbers import Real
from pathlib import Path

from usability_release_v6 import assess as previous_assess

SPEC = json.loads(Path(__file__).with_name('usability_acceptance_v8.json').read_text())


def assess(time, positions, *, observation='native', requested_stroke_rad=None,
           **evidence):
    original = previous_assess(time, positions, observation=observation, **evidence)
    result = copy.deepcopy(original)
    result.update(revision=SPEC['revision'], legacy_v6=original,
                  requested_stroke_rad=requested_stroke_rad,
                  historical_qualification_credit=False)
    if observation == 'output81':
        return result  # The independent output observation contract is unchanged.
    if requested_stroke_rad is not None and (
            isinstance(requested_stroke_rad, bool) or not isinstance(requested_stroke_rad, Real)
            or not math.isfinite(requested_stroke_rad) or requested_stroke_rad <= 0):
        raise ValueError('Positive finite predeclared free-leg stroke required')
    defined = requested_stroke_rad is not None and original['release_kind'] == 'moving'
    policy = SPEC['normal_release']
    limit = (max(policy['overshoot_floor_bins'] * policy['position_bin_rad'],
                 policy['overshoot_fraction_of_declared_free_stroke'] * requested_stroke_rad)
             if defined else None)
    for row in result['recovery'].values():
        row['overshoot_limit_rad'] = limit
        row['checks']['recovery_interval_excursion'] = bool(defined and
            row['metrics']['maximum_excursion_outside_recovery_interval_rad'] <=
            limit + policy['comparison_epsilon_rad'])
        row['passed'] = all(row['checks'].values())
    result['evidence']['declared_free_stroke'] = defined
    result['eligible'] = bool(original['eligible'] and defined)
    numerical = all(row['passed'] for row in result['recovery'].values())
    result.update(recovery_numerically_passed=numerical,
                  status=('passed' if numerical else 'failed') if result['eligible']
                  else ('not_covered' if not defined else 'ineligible'),
                  prospective_validation_required=True, hardware_admission=False,
                  goal_complete=False)
    if not defined:
        result['reason'] = 'Moving release needs predeclared free stroke; held-only release needs a separate prospective envelope'
    return result
