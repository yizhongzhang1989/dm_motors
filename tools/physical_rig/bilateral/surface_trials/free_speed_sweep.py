"""Finite free-space speed sweep and fixed-time withdrawal; no motor I/O.

Position ramps prescribe loader input, not achieved A/B speed. The final ramp
continues up to 26 s so actual pre-release motion can be checked independently.
"""
from contact_approach_hold import POSITION_BIN, LOWER, UPPER, P_CODE, D_CODE, finite

DURATION, TRAVEL, RESERVE, EDGE = 26., .125, .15, .25
# Start, duration, signed C target speed. Each completed leg travels .075 rad.
LEGS = ((1., 4., .02), (6., 4., -.02),
        (11., 1.75, .05), (13.5, 1.75, -.05),
        (16., 1., .1), (18., 1., -.1))
FINAL_START, FINAL_RATE = 25., -.05
PHASES = (0., 1., 5., 6., 10., 11., 12.75, 13.5, 15.25,
          16., 17., 18., 19., 25., 26.)
MOTION_WINDOWS = ((1.5, 4.5, .02), (6.5, 9.5, -.02),
                  (11.5, 12.25, .05), (14., 14.75, -.05),
                  (16.35, 16.65, .1), (18.35, 18.65, -.1))
PLATEAU_WINDOWS = ((19.5, 21.5), (22., 24.))
FINAL_CLEARANCE_WINDOW = (24., 25.5)
MIN_FREE_CLEARANCE = RESERVE
MOVING_RELEASE_WINDOW = .5
MIN_DISPLACEMENT, MAX_DISPLACEMENT = -.04375, .075
NOMINAL_SPEED_MAX = .1


def integrated_edge(x):
    """Integral of a quintic velocity transition from zero to one."""
    x = min(1., max(0., x))
    return x**4*(2.5-3*x+x*x)


def leg_position(elapsed, duration, rate):
    if elapsed <= 0:
        return 0.
    if elapsed < EDGE:
        return rate*EDGE*integrated_edge(elapsed/EDGE)
    if elapsed <= duration-EDGE:
        return rate*(elapsed-EDGE/2)
    if elapsed < duration:
        u = (elapsed-duration+EDGE)/EDGE
        return rate*(duration-1.5*EDGE+EDGE*(u-integrated_edge(u)))
    return rate*(duration-EDGE)


def displacement(t):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite free-speed input')
    position = sum(leg_position(t-start, duration, rate)
                   for start, duration, rate in LEGS)
    elapsed = t-FINAL_START
    if elapsed > 0:
        position += FINAL_RATE*(EDGE*integrated_edge(elapsed/EDGE)
                                if elapsed < EDGE else elapsed-EDGE/2)
    return position


def target_at(index, anchor):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite 500 Hz index required')
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native anchor required')
    code = anchor+round(displacement(index/500.)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('Native position range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def position_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Valid axis and origin required')
    if axis == 2:
        return max(origin-TRAVEL, LOWER+RESERVE), min(origin+TRAVEL, UPPER-RESERVE)
    return origin-TRAVEL, origin+TRAVEL


def check_position(axis, position, origin):
    lo, hi = position_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError(f'Free-speed position boundary on axis {axis}: {position} outside [{lo}, {hi}]')


def entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current coordinates required')
    clearance = positions[2]-LOWER
    nearest = min(clearance, UPPER-positions[2])
    if nearest < RESERVE+TRAVEL+POSITION_BIN:
        raise ValueError('Free entry lacks stroke, surface reserve and one position bin')
    if not all(-12.5+TRAVEL+POSITION_BIN <= positions[a] <= 12.5-TRAVEL-POSITION_BIN
               for a in (1, 3)):
        raise ValueError('A/C native headroom unavailable')
    return dict(clearance=clearance, nearest_surface_clearance=nearest,
                commanded_C_extrema=[MIN_DISPLACEMENT, MAX_DISPLACEMENT],
                spatial_bounds={a: position_bounds(a, p) for a, p in positions.items()},
                nominal_command_speed_max=NOMINAL_SPEED_MAX, speed_limit=.5,
                native_effort_limit=.8, free_surface_reserve=RESERVE,
                hardware_admission=False, contact_proven=False,
                free_region_qualified=False, target_excursion_is_not_actual_travel=True)
