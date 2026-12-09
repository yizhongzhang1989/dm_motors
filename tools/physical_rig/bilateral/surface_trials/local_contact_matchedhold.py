"""Single positive26s input with a long plateau and direct held-load withdrawal.

Reduce target amplitude to match the previous high-load reference.
Keep the finite source lifetime and local physical bounds.
Neither target constancy nor clock windows prove steady physical contact.
"""
from local_contact_hold import (
    POSITION_BIN, DURATION, P_CODE, D_CODE, TRAVEL, LOWER, UPPER,
    finite, smooth, position_bounds, check_position, entry as local_entry,
)

PHASES = (0., 1., 5., 13., 15., 23.5, 25.5, 26.)
MIN_DISPLACEMENT, MAX_DISPLACEMENT = 0., .04
PLATEAU_WINDOWS = ((13., 15.), (23.5, 25.5))
HIGH_LOAD_WINDOW = (24., 25.5)
MIN_REPORTED_AB_LOAD = .15
MATCHED_LOAD_RELATIVE_TOLERANCE = .20
NOMINAL_SPEED_MAX = 1.875*MAX_DISPLACEMENT/4.


def displacement(t):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite long-hold input')
    return MAX_DISPLACEMENT*smooth((t-1.)/4.) if t <= 5. else MAX_DISPLACEMENT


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
    geometry.update(commanded_C_extrema=[MIN_DISPLACEMENT, MAX_DISPLACEMENT],
                    commanded_C_plateaus=[MAX_DISPLACEMENT],
                    nominal_command_speed_max=NOMINAL_SPEED_MAX,
                    actual_axis_travel_limit=TRAVEL,
                    target_excursion_is_not_actual_travel=True)
    return geometry
