"""Prospective geometry screen for the fixed positive-face held experiment.

This checks a recorded absolute-coordinate interval against an independently registered
native-position region. Passing does not establish contact, load, stationarity,
coordinate calibration, or hardware admission. Those require separate evidence.
"""
import math
from numbers import Real

POSITION_BIN = 25.0 / 65535.0


def assess(absolute_B, *, native_loaded_region, nominal_positive_face):
    """Reserve one native position code on both sides of the entry estimate.

    The region and face must come from pre-existing independent evidence, not
    the trial being assessed. No per-trial coordinate zero is introduced.
    """
    if not isinstance(native_loaded_region, (tuple, list)) or len(native_loaded_region) != 2:
        raise ValueError('Two independent native-region endpoints required')
    lower, upper = native_loaded_region
    values = (absolute_B, lower, upper, nominal_positive_face)
    if any(isinstance(v, bool) or not isinstance(v, Real) or not math.isfinite(v)
           for v in values):
        raise ValueError('Finite numeric native coordinates required')
    if not lower < nominal_positive_face < upper:
        raise ValueError('Independent region must contain the positive face')
    allowed_lower = lower + POSITION_BIN
    allowed_upper = min(upper, nominal_positive_face) - POSITION_BIN
    if allowed_lower > allowed_upper:
        raise ValueError('Region cannot contain the reserved entry interval')
    ready = allowed_lower <= absolute_B <= allowed_upper
    return dict(
        geometry_ready=ready,
        absolute_B=absolute_B,
        independent_native_region=[lower, upper],
        nominal_positive_face=nominal_positive_face,
        reserved_native_code_rad=POSITION_BIN,
        allowed_absolute_entry=[allowed_lower, allowed_upper],
        allowed_gap=[nominal_positive_face-allowed_upper,
                     nominal_positive_face-allowed_lower],
        current_gap=nominal_positive_face-absolute_B,
        contact_proven=False,
        hardware_admission=False,
        required_next_evidence='Fresh actual loaded region, sustained load and stationary hold',
    )
