"""Finite two-level loading and reverse input for bounded high-K screening.

The smaller target is selected for the original C source torque guard. Actual
travel, source feedback age, native torque and speed limits are unchanged.
This module provides no hardware admission or contact qualification.
"""
from local_contact_hold import (
    POSITION_BIN, DURATION, P_CODE, D_CODE, TRAVEL, LOWER, UPPER,
    finite, smooth, position_bounds, check_position, entry as local_entry,
)

PHASES = (0., 1., 5., 8., 12., 16., 22., 26.)
FIRST, FORWARD, REVERSE = .03, .06, -.04
PLATEAU_WINDOWS = ((5.5, 7.5), (13., 15.5), (23., 25.5))


def displacement(t):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite high-range input')
    if t <= 5.:
        return FIRST*smooth((t-1.)/4.)
    if t <= 8.:
        return FIRST
    if t <= 12.:
        return FIRST+(FORWARD-FIRST)*smooth((t-8.)/4.)
    if t <= 16.:
        return FORWARD
    return FORWARD+(REVERSE-FORWARD)*smooth((t-16.)/6.)


def target_at(index, anchor):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite500Hz index required')
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native anchor required')
    code = anchor+round(displacement(index/500.)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('Native position range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def entry(positions):
    geometry = local_entry(positions)
    geometry.pop('commanded_C_travel')
    geometry.update(commanded_C_extrema=[REVERSE, FORWARD],
                    commanded_C_plateaus=[FIRST, FORWARD, REVERSE],
                    nominal_command_speed_max=1.875*(FORWARD-REVERSE)/6.,
                    actual_axis_travel_limit=TRAVEL,
                    target_excursion_is_not_actual_travel=True)
    return geometry
