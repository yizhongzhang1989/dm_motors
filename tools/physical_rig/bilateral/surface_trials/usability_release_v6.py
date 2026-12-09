"""Prospective output-A quiescent range and drift assessment; saved data only.

Keep v5 intact. This is an observed engineering envelope, not a sensor noise
calibration or a live protection change. Fresh validation is required.
"""
import copy
import json
from pathlib import Path

import numpy as np

from usability_release_v5 import assess as previous_assess

SPEC = json.loads(Path(__file__).with_name('usability_acceptance_v6.json').read_text())


def assess(time, positions, *, observation='native', **evidence):
    original = previous_assess(time, positions, observation=observation, **evidence)
    result = copy.deepcopy(original)
    if observation == 'output81':
        policy = SPEC['output_A_quiescent_observation']
        epsilon = SPEC['normal_release']['comparison_epsilon_rad']
        t = np.asarray(time, dtype=float)
        a = np.asarray(positions['A'], dtype=float)
        a = a - a[0]
        row = result['recovery']['A']
        row['checks']['terminal_range'] = (
            row['metrics']['terminal_range_rad'] <= policy['terminal_range_rad'] + epsilon)
        blocks = []
        for index in range(policy['blocks']):
            lo = policy['settled_window_s'][0] + index * policy['block_seconds']
            hi = lo + policy['block_seconds']
            selected = (t >= lo) & (t < hi)
            # The inherited coverage validator requires a full five seconds
            # with gaps <=20ms. Do not extrapolate or substitute a new window.
            if not np.any(selected):
                raise ValueError('Missing settled observation block')
            blocks.append(dict(window=[lo, hi], samples=int(np.sum(selected)),
                               median_rad=float(np.median(a[selected]))))
        median_range = float(np.ptp([b['median_rad'] for b in blocks]))
        row['metrics']['settled_halfsecond_blocks'] = blocks
        row['metrics']['settled_halfsecond_median_range_rad'] = median_range
        row['metrics']['terminal_range_limit_rad'] = policy['terminal_range_rad']
        row['checks']['settled_median_range'] = (
            median_range <= policy['median_range_rad'] + epsilon)
        row['passed'] = all(row['checks'].values())
    numerical = all(row['passed'] for row in result['recovery'].values())
    result.update(revision=SPEC['revision'], legacy_v5=original,
                  recovery_numerically_passed=numerical,
                  status=('passed' if numerical else 'failed')
                  if result['eligible'] else 'ineligible',
                  prospective_validation_required=True,
                  hardware_admission=False, goal_complete=False)
    return result
