"""Prospective two-load positive contact with a moving fixed-end release.

Pure trajectory math. Reference motion is not evidence of actual motion.
Physical bounds are exactly those of the qualified local hold profile.
"""
import positive_local_hold26 as hold
from positive_local_hold26 import (
    LOWER, UPPER, POSITION_BIN, ENTRY_ARITHMETIC_EPSILON, finite, smooth,
    DURATION, TRAVEL, LOCAL_TRAVEL, P_CODE, D_CODE, ENTRY_MIN, ENTRY_MAX,
    PENETRATION_LIMIT, physical_bounds, physical_sample, position_bounds,
    check_sample,
)

PHASES = (0., 1., 9., 14., 19., 25.5, 26.)


def displacement(t, clearance):
    hold.displacement(t, clearance)  # Preserve finite time/entry validation.
    first = clearance + .040
    if t <= 9.:
        return -first * smooth((t - 1.) / 8.)
    if t <= 14.:
        return -first
    if t <= 25.5:
        return -(first + .020 * smooth((t - 14.) / 5.))
    return -(first + .020 + .030 * (t - 25.5))


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000 or type(anchor) is not int:
        raise ValueError('Exact26s/500Hz index and native anchor required')
    code = anchor + round(displacement(index / 500., clearance) / POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def entry(positions):
    result = hold.entry(positions)
    gap = result['clearance']
    result.update(commanded_C_extrema=[displacement(26., gap), 0.],
                  first_plateau=-(gap+.040), second_plateau=-(gap+.060),
                  nominal_command_speed_max=.030,
                  release_face='positive_contact_moving',
                  final_ramp=[25.5, 26.], actual_motion_proven=False)
    return result
