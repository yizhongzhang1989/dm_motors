"""Offline negative-face held response, separate from reference compatibility.

A historical loaded-position band is a population description, not a bilateral
position target for every load. Preserve its score, but assess surface reach in
the loading direction and retain the independently established penetration cap.
All original coverage, load and stationarity checks remain necessary. This is
engineering evidence at the known fixture, not calibrated contact or admission.
Callers must independently audit raw joins, reference identities and the whole
cycle's motion/force/STOP checks. Never use this result to grant historical runs
new prospective qualification.
"""
import copy
import math

import numpy as np

from registered_native_region import assess as registered_assess, combine


NEGATIVE_FACE = -334.6834718193886
PENETRATION_CAP = .05  # Existing fixture motion limit; not a new tolerance.
REGION_CHECKS = {'native_B_loaded_region', 'output_B_loaded_region',
                 'registered_reference_load_population'}


def _negative_assess(native_B, output_B, *, held, reference, epoch, output_region):
    """Use the original held window, fixed reference frame, and raw observations.

    native_B has time/integer-code/software-absolute columns. output_B has
    time/register81 columns in its own unchanged channel. The output band must
    be the independently registered band, never one fitted to this capture.
    The lower reference is independent and need not contain the nominal face.
    """
    try:
        window = held['legacy']['window']
        low, high = map(float, output_region)
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError('Original held window and independent output band required') from error
    if (not math.isfinite(low) or not math.isfinite(high) or not low < high
            or any(isinstance(v, bool) for v in output_region)):
        raise ValueError('Finite increasing output band required')
    # This also validates the complete original held checks, registration,
    # original clock, native wrap, epoch anchor, and absolute/code mapping.
    registered = registered_assess(native_B, window=window, reference=reference, epoch=epoch)
    combined = combine(held, registered)
    if reference['pmax'] != 12.5 or reference.get('loading_direction') != -1 or reference.get('fixture_face') != NEGATIVE_FACE or any(abs(v-NEGATIVE_FACE)>PENETRATION_CAP for v in reference['absolute_region']):
        raise ValueError('Independent region must describe the independently registered negative face')
    old_output = held['legacy'].get('observations', {}).get('output_B')
    out = np.asarray(output_B, dtype=float)
    if (out.ndim != 2 or out.shape[1] != 2 or len(out) < 2
            or not np.isfinite(out).all() or np.any(np.diff(out[:, 0]) <= 0)):
        raise ValueError('Finite strictly ordered register81 observations required')
    begin, end = window
    native = np.asarray(native_B, dtype=float)
    native = native[(native[:, 0] >= begin) & (native[:, 0] <= end)]
    out = out[(out[:, 0] >= begin) & (out[:, 0] <= end)]
    covered = bool(len(out) >= 2 and out[0, 0]-begin <= .02
                   and end-out[-1, 0] <= .02 and np.max(np.diff(out[:, 0])) <= .02)
    if len(out):
        median = float(np.median(out[:, 1]))
        # Refuse a different output population than the independently audited
        # original evaluator, including a hand-picked shorter held window.
        if (not isinstance(old_output, dict) or old_output.get('samples') != len(out)
                or old_output.get('median') != median
                or old_output.get('range') != float(np.ptp(out[:, 1]))
                or old_output.get('covered') != covered):
            raise ValueError('Output observations differ from original held assessment')
    else:
        median = None
    legacy_output = bool(median is not None and low <= median <= high)
    if legacy_output != held['checks']['output_B_loaded_region']:
        raise ValueError('Output band does not reproduce original compatibility check')

    codes = native[:, 1]
    native_reached = bool(len(codes) >= 2 and np.max(codes) <= registered['reference_region_codes'][1])
    fixed_absolute = codes * (2*reference['pmax']/65535) - reference['pmax'] + reference['native_to_absolute_offset']
    penetration = float(NEGATIVE_FACE-np.min(fixed_absolute)) if len(codes) else None
    checks = {k: v for k, v in combined['checks'].items() if k not in REGION_CHECKS}
    checks.update(
        raw_output_B_coverage=covered,
        native_B_reached_surface_side=native_reached,
        raw_native_B_original_stationarity=bool(len(codes) >= 2 and np.ptp(codes) <= 2),
        output_B_reached_surface_side=bool(len(out) >= 2 and np.max(out[:, 1]) <= high),
        native_B_original_penetration_limit=bool(penetration is not None and penetration <= PENETRATION_CAP),
    )
    return dict(
        bounded_loaded_surface_response_supported=all(checks.values()), checks=checks,
        original_held=copy.deepcopy(held), registered_reference_compatibility=combined,
        historical_region_compatible=bool(registered['checks']['native_B_loaded_region'] and legacy_output),
        experimental_load_population_compatible=held['checks'].get('registered_reference_load_population'),
        window=list(window), native_median_code=registered['native_median_code'],
        output_median=median, maximum_registered_native_penetration=penetration,
        independent_output_region=[low, high], original_penetration_cap=PENETRATION_CAP,
        original_scores_preserved=True, hardware_admission=False, contact_proven=False,
        physical_stiffness_qualified=False, whole_cycle_qualified=False,
        scope='Stable loaded response on the known negative surface side, within the original '
              'penetration cap. Historic region/load compatibility is separate. Approach, '
              'full-cycle physical guards, free motion, lightness, release and repeatability '
              'remain separate requirements. No material/compliance calibration or historical credit.')


def assess(native_B, output_B, *, held, reference, epoch, output_region, loading_direction=1):
    if type(loading_direction) is not int or loading_direction not in (-1, 1):
        raise ValueError('Explicit signed loading direction required')
    if loading_direction == 1:
        from held_surface_reach import assess as positive_assess
        return positive_assess(native_B, output_B, held=held, reference=reference,
                               epoch=epoch, output_region=output_region)
    return _negative_assess(native_B, output_B, held=held, reference=reference,
                            epoch=epoch, output_region=output_region)
