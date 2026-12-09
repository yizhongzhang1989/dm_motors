"""One finite approach toward the known lower surface; no motor I/O.

The geometry describes the present fixture corridor, not arbitrary objects.
Actual B progress and stopping clearance require independent supervision.
"""
import math

POSITION_BIN = 25/65535
LOWER, UPPER = -334.6834718193886, -328.99126610741183
DURATION, TRAVEL = 46., 2.10
START, EDGE, RATE = 1., 1., .05
P_CODE, D_CODE = 82, 1638
TARGET_CLEARANCE, STOP_CLEARANCE = .060, .030
NEAR_CLEARANCE, NEAR_SPEED = .150, .20
SPEED, EFFORT = .5, .8


def finite(v):
    return type(v) in (int, float) and math.isfinite(v)


def motion_end(distance):
    if not finite(distance) or not 1.8 <= distance <= 2.05:
        raise ValueError('Selected approach distance must be1.8..2.05rad')
    end = START+distance/RATE+EDGE
    if DURATION-end < 3.:
        raise ValueError('Approach needs at least3s terminal hold')
    return end


def edge_integral(x):
    return 2.5*x**4-3*x**5+x**6


def displacement(t, distance):
    end = motion_end(distance)
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite46s approach')
    elapsed, duration = t-START, end-START
    if elapsed <= 0: return 0.
    if elapsed >= duration: return distance
    if elapsed < EDGE: return RATE*EDGE*edge_integral(elapsed/EDGE)
    if elapsed > duration-EDGE:
        return distance-RATE*EDGE*edge_integral((duration-elapsed)/EDGE)
    return RATE*(elapsed-EDGE/2)


def velocity(t, distance):
    end = motion_end(distance)
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite46s approach')
    if t <= START or t >= end: return 0.
    x = min((t-START)/EDGE, (end-t)/EDGE, 1.)
    return RATE*(10*x**3-15*x**4+6*x**5)


def target_at(index, anchor, distance):
    if type(index) is not int or not 0 <= index <= 23000:
        raise ValueError('Exact46s/500Hz index required')
    if type(anchor) is not int or not 0 <= anchor < 65535:
        raise ValueError('Native C anchor required')
    code = anchor+round(displacement(index/500., distance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('Approach left native C position range')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def position_bounds(axis, origin):
    if type(axis) is not int or axis not in (1,2,3) or not finite(origin):
        raise ValueError('Axis and finite current origin required')
    if axis == 1: return origin-TRAVEL, origin+.05
    if axis == 3: return origin-.05, origin+TRAVEL
    return max(origin-TRAVEL, LOWER+STOP_CLEARANCE), min(origin+.05, UPPER-STOP_CLEARANCE)


def check_position(axis, position, origin):
    lo, hi = position_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError(f'Approach axis{axis} outside [{lo},{hi}]: {position}')


def check_sample(axis, position, origin, measured_velocity):
    check_position(axis, position, origin)
    if not finite(measured_velocity) or abs(measured_velocity) > SPEED:
        raise ValueError('Approach velocity exceeds original .5rad/s limit')
    if axis == 2 and position-LOWER < NEAR_CLEARANCE and abs(measured_velocity) > NEAR_SPEED:
        raise ValueError('Approach B near-surface velocity exceeds .20rad/s')


def entry(positions):
    if set(positions) != {1,2,3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current positions required')
    distance = positions[2]-LOWER-TARGET_CLEARANCE
    end = motion_end(distance)
    bounds = {a:position_bounds(a,p) for a,p in positions.items()}
    for axis in (1,3):
        lo, hi = bounds[axis]
        if not -12.5+POSITION_BIN <= lo < hi <= 12.5-POSITION_BIN:
            raise ValueError('Approach lacks A/C native headroom')
    return dict(clearance=positions[2]-LOWER, distance=distance, motion_end=end,
                terminal_hold=DURATION-end, duration=DURATION, spatial_bounds=bounds,
                commanded_C_extrema=[0.,distance], nominal_command_speed_max=RATE,
                planned_B_terminal_clearance=TARGET_CLEARANCE, minimum_B_clearance=STOP_CLEARANCE,
                near_surface_velocity=dict(clearance=NEAR_CLEARANCE,speed=NEAR_SPEED),
                native_effort_limit=EFFORT, hardware_admission=False,
                target_excursion_is_not_actual_travel=True)
