"""Fixed near upper-face cycle with350mrad withdrawal and a moving26s endpoint.

Pure plan and physical geometry. Commanded penetration does not prove contact.
The host source remains the existing finite 837 executable.
"""
import math
from approach_lower46 import LOWER, UPPER, POSITION_BIN

DURATION = 26.
TRAVEL = LOCAL_TRAVEL = .4
ENTRY_MIN, ENTRY_MAX = .015, .045
PENETRATION_LIMIT, MIN_CLEARANCE = .05, .15
P_CODE, D_CODE = 164, 1638
PHASES = (0., 1., 2., 8., 9., 15., 16., 26.)
PLATEAU_WINDOWS = ((11.5, 14.5),)
MOTION_WINDOWS = ((23., 25.5, 1),)
C_APPROACH_DIRECTION, C_RELEASE_DIRECTION = -1, 1
WITHDRAWAL = .350
WITHDRAWAL_SPEED = WITHDRAWAL / 10.5
FACE = 'positive_near_full_cycle_moving_release'
PROTOCOL = 'fixed_positive_near_full_cycle26_D2_P164_withdraw35_v1'


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def ramp_integral(x):
    """Integral of a one-second half-cosine velocity ramp, for x in [0,1]."""
    return .5 * (x - math.sin(math.pi*x)/math.pi)


def displacement(t, clearance):
    if (not finite(t) or not 0 <= t <= DURATION or not finite(clearance)
            or not ENTRY_MIN-1e-12 <= clearance <= ENTRY_MAX+1e-12):
        raise ValueError('Finite26s and upper-face15..45mrad entry required')
    excursion = clearance + .040
    speed = excursion / 7.
    if t <= 1.:
        return 0.
    if t < 2.:
        return -speed*ramp_integral(t-1.)
    if t <= 8.:
        return -speed*(t-1.5)
    if t < 9.:
        x = t-8.
        return -speed*(6.5+x-ramp_integral(x))
    if t <= 15.:
        return -excursion
    if t < 16.:
        return -excursion+WITHDRAWAL_SPEED*ramp_integral(t-15.)
    return -excursion+WITHDRAWAL_SPEED*(t-15.5)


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
        raise ValueError('Known axis and finite origin required')
    if axis == 2:
        return max(origin-TRAVEL, LOWER+MIN_CLEARANCE), min(origin+TRAVEL, UPPER+PENETRATION_LIMIT)
    return origin-TRAVEL, origin+TRAVEL


def physical_sample(axis, position, origin, velocity):
    lo, hi = physical_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('Full-cycle spatial bound exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Original speed bound exceeded')
    if axis == 2 and min(position-LOWER, UPPER-position) < .03 and abs(velocity) > .20:
        raise ValueError('B near-face speed exceeds .20rad/s')


position_bounds, check_sample = physical_bounds, physical_sample


def physical_entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite absolute positions required')
    bounds = {a: physical_bounds(a, p) for a, p in positions.items()}
    for a in (1, 3):
        if not -12.5+POSITION_BIN <= bounds[a][0] < bounds[a][1] <= 12.5-POSITION_BIN:
            raise ValueError('Native headroom unavailable')
    if not LOWER+MIN_CLEARANCE+POSITION_BIN <= positions[2] <= UPPER+PENETRATION_LIMIT-POSITION_BIN:
        raise ValueError('Physical face reserve or penetration boundary')
    return dict(spatial_bounds=bounds, hardware_admission=False)


def entry(positions):
    result = physical_entry(positions)
    gap = UPPER-positions[2]
    displacement(0., gap)
    excursion = gap+.040
    maximum_excursion = max(excursion, abs(WITHDRAWAL-excursion))
    if maximum_excursion+2*POSITION_BIN >= TRAVEL:
        raise ValueError('Approach command lacks original travel headroom')
    result.update(clearance=gap, upper_clearance=gap, duration=DURATION,
                  commanded_C_extrema=[-excursion, max(0., WITHDRAWAL-excursion)], maximum_command_excursion=maximum_excursion,
                  nominal_command_speed_max=max(excursion/7., WITHDRAWAL_SPEED),
                  source_direction_C=C_RELEASE_DIRECTION, approach_direction_C=-1,
                  intended_final_direction_A_B=-1, local_penetration_limit=PENETRATION_LIMIT,
                  release_face=FACE, plateau_windows=[list(v) for v in PLATEAU_WINDOWS],
                  held_before_release_window=None, motion_before_release_window=[25.5, 26.],
                  free_response_window=[23., 25.5], requested_A_stroke=2.5*WITHDRAWAL_SPEED,
                  original_global_native_travel_guard=TRAVEL,
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result
