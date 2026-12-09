"""Finite passive positive C entry adjustment; no I/O or performance credit.

A/B remain disabled. A/C actual negative entry is assessed independently;
neither commanded travel nor opposing equal movement proves that entry.
The retained producer keeps its .65 Nm projection and .70 Nm guard.
"""
import math
from free_speed_sweep import leg_position

PROFILE_ID = PROTOCOL = 'bounded_passive_ac_entry25_v1'
FACE = 'passive_ac_entry25'
POSITION_BIN = 25 / 65535
LOWER, UPPER = -334.6834718193886, -328.99126610741183
DURATION, TRAVEL = 26., .05
ENTRY_MIN, ENTRY_MAX = .022, .026
RESERVE = .020 - 2*POSITION_BIN
REVERSE_ALLOWANCE = .020
P_CODE, RETURN_P_CODE, D_CODE = 246, 82, 2457
GAIN_TRANSITION = (18., 18.5)
START, LEG_DURATION, NOMINAL_SPEED_MAX = .5, 1.5, .020
MIN_DISPLACEMENT, MAX_DISPLACEMENT = 0., .025
C_RELEASE_DIRECTION = 1


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def valid_clearance(clearance):
    # Passive framework carries upper-face clearance. This operation explicitly
    # requires the opposite, negative-face B entry; no coordinate is reset.
    if not finite(clearance):
        raise ValueError('Finite upper-face B clearance required')
    gap = UPPER - LOWER - clearance
    rounding = 8*math.ulp(LOWER)
    if not ENTRY_MIN-rounding <= gap <= ENTRY_MAX+rounding:
        raise ValueError('Disabled B must start 22..26mrad above the lower face')


def gain_code(index):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact 500Hz/26s source index required')
    if index <= 9000:
        return P_CODE
    if index >= 9250:
        return RETURN_P_CODE
    u = (index - 9000) / 250.
    smooth = u*u*u*(10. + u*(-15. + 6.*u))
    return int(math.floor(P_CODE - (P_CODE-RETURN_P_CODE)*smooth + .5))


def damping_code(index):
    gain_code(index)
    return D_CODE


def displacement(t, clearance):
    valid_clearance(clearance)
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Finite source time in 0..26s required')
    return leg_position(t-START, LEG_DURATION, NOMINAL_SPEED_MAX)


def target_at(index, anchor, clearance):
    p_code = gain_code(index)
    if type(anchor) is not int or not 0 <= anchor < 65535:
        raise ValueError('Interior native C anchor required')
    code = anchor + round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native position range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(p_code+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def physical_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Known axis and finite origin required')
    offsets = {1: (-TRAVEL, REVERSE_ALLOWANCE),
               2: (-2*POSITION_BIN, 2*POSITION_BIN),
               3: (-REVERSE_ALLOWANCE, TRAVEL)}[axis]
    return origin+offsets[0], origin+offsets[1]


def physical_sample(axis, position, origin, velocity):
    lo, hi = physical_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('Directional passive entry-adjustment travel exceeded')
    if axis == 2 and not LOWER+RESERVE <= position <= UPPER-RESERVE:
        raise ValueError('Stationary B surface reserve exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Original global speed limit exceeded')


def physical_entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(p) for p in positions.values()):
        raise ValueError('Three finite original positions required')
    valid_clearance(UPPER-positions[2])
    bounds = {a: physical_bounds(a, p) for a, p in positions.items()}
    for axis in (1, 3):
        lo, hi = bounds[axis]
        if not -12.5+POSITION_BIN <= lo < hi <= 12.5-POSITION_BIN:
            raise ValueError('Directional A/C native headroom unavailable')
    return dict(spatial_bounds=bounds, hardware_admission=False)


def entry(positions):
    result = physical_entry(positions)
    result.update(profile_id=PROFILE_ID, clearance=UPPER-positions[2],
        duration=DURATION, commanded_C_extrema=[MIN_DISPLACEMENT, MAX_DISPLACEMENT],
        nominal_command_speed_max=NOMINAL_SPEED_MAX, source_direction_C=1,
        intended_direction_A=-1, A_B_disabled_required=True,
        B_stationarity_rad=2*POSITION_BIN, free_surface_reserve=RESERVE,
        source_gain_schedule=dict(measurement_code=P_CODE, return_code=RETURN_P_CODE,
                                  quintic_transition_s=list(GAIN_TRANSITION)),
        source_damping_codes=[D_CODE], actual_motion_proven=False,
        actual_pose_return_proven=False, bilateral_credit=0, lightness_credit=0)
    return result


position_bounds, check_sample = physical_bounds, physical_sample
