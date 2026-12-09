"""Finite positive loading followed by negative C input near the lower face.

Target excursion and actual travel are distinct: the P-controlled loader may
request +.08 rad, but all axes retain the existing +/-.05 rad physical bounds.
The unchanged live .70 Nm source gate can reject this plan if C is blocked.
No hardware I/O or contact qualification is provided by this module.
"""
from local_contact_hold import (
    POSITION_BIN, DURATION, P_CODE, D_CODE, TRAVEL, LOWER, UPPER,
    finite, smooth, position_bounds, check_position, entry as local_entry,
)

PHASES = (0., 1., 9., 15., 21., 26.)
FORWARD, REVERSE = .08, -.04


def displacement(t):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite bidirectional input')
    if t <= 9.:
        return FORWARD*smooth((t-1.)/8.)
    if t <= 15.:
        return FORWARD
    return FORWARD+(REVERSE-FORWARD)*smooth((t-15.)/6.)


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
                    nominal_command_speed_max=1.875*(FORWARD-REVERSE)/6.,
                    actual_axis_travel_limit=TRAVEL,
                    target_excursion_is_not_actual_travel=True)
    return geometry
