"""K200 positive-face approach and two held loads; no motor I/O.

The final reference remains gap+.060. Earlier gap+.045 loading allows a
four-second first hold; actual contact and stationarity must be measured.

C moves negative, A/B positive. Commanded penetration is not evidence of
contact, and source-reference speed is not a bound on actual motor speed.
"""
from contact_k200_load26 import (
    LOWER, UPPER, POSITION_BIN, ENTRY_ARITHMETIC_EPSILON, finite, smooth,
)

DURATION = 26.
TRAVEL = LOCAL_TRAVEL = .35
PHASES = (0., 1., 17., 21., 23., 25., 26.)
PLATEAU_WINDOWS = ((19.,20.),(24.,25.))
HELD_WINDOW = (24.,26.)
MOTION_WINDOWS = ()
FACE = "positive_contact_hold"
PROTOCOL = "fixed_positive_contact_hold26_v1"
C_RELEASE_DIRECTION = -1
P_CODE, D_CODE = 82, 164
ENTRY_MIN, ENTRY_MAX = .15, .23
PENETRATION_LIMIT = .05


def displacement(t, clearance):
    if (not finite(t) or not 0 <= t <= DURATION or not finite(clearance)
            or not ENTRY_MIN-ENTRY_ARITHMETIC_EPSILON <= clearance
            <= ENTRY_MAX+ENTRY_ARITHMETIC_EPSILON):
        raise ValueError('Finite26s and positive-face150..230mrad entry required')
    first = clearance + .045
    if t <= 17.:
        return -first*smooth((t-1.)/16.)
    if t <= 21.:
        return -first
    return -(first + .015*smooth((t-21.)/2.))


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000 or type(anchor) is not int:
        raise ValueError('Exact26s/500Hz index and native anchor required')
    code = anchor + round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def physical_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Finite origin and known axis required')
    if axis in (1, 3):
        return origin-LOCAL_TRAVEL, origin+LOCAL_TRAVEL
    return max(origin-LOCAL_TRAVEL, LOWER+.15), min(origin+LOCAL_TRAVEL, UPPER+PENETRATION_LIMIT)


def physical_sample(axis, position, origin, velocity):
    lo, hi = physical_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('Positive-contact spatial boundary exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Positive-contact speed exceeds .5rad/s')
    if axis == 2 and min(position-LOWER, UPPER-position) < .03 and abs(velocity) > .20:
        raise ValueError('B speed inside30mrad of either face exceeds .20rad/s')


position_bounds = physical_bounds
check_sample = physical_sample


def entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current positions required')
    clearance = UPPER-positions[2]
    displacement(DURATION, clearance)
    bounds = {axis: position_bounds(axis, value) for axis, value in positions.items()}
    for axis in (1, 3):
        if not -12.5+POSITION_BIN <= bounds[axis][0] < bounds[axis][1] <= 12.5-POSITION_BIN:
            raise ValueError('A/C native headroom unavailable')
    return dict(clearance=clearance, upper_clearance=clearance, duration=DURATION,
                spatial_bounds=bounds, commanded_C_extrema=[-(clearance+.060), 0.],
                first_plateau=-(clearance+.045), second_plateau=-(clearance+.060),
                nominal_command_speed_max=max(1.875*(clearance+.045)/16., 1.875*.015/2.),
                local_penetration_limit=PENETRATION_LIMIT, release_face='positive_contact_hold',
                hardware_admission=False, contact_proven=False,
                target_excursion_is_not_actual_travel=True)
