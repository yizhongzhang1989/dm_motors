"""One K200 contact/withdrawal input from 195..205 mrad free clearance.

The 60 mrad nominal loading and P82/D1638 source gains are retained from
AB805. Approach ends at 10 s; contact is scored at 12..15 s. Withdrawal
provides 130 mrad nominal surface clearance at 21 s, before the unchanged
21..25.5 s, 60 mrad/s free leg. Actual contact, clearance and source effort
must still be established from observations; this module performs no I/O.
"""
import math

POSITION_BIN = 25 / 65535
LOWER, UPPER = -334.6834718193886, -328.99126610741183
TRAVEL = LOCAL_TRAVEL = .4
PENETRATION_LIMIT, MIN_CLEARANCE = .05, .15
DURATION = 26.
P_CODE, D_CODE = 82, 1638
ENTRY_MIN, ENTRY_MAX = .195, .205
FIRST_EXTRA = SECOND_EXTRA = .060
APPROACH_START, APPROACH_END = 1., 10.
WITHDRAW_START, WITHDRAW_EDGE, WITHDRAW_SPEED = 15.5, .5, .035
FREE_RAMP_START, FREE_RAMP_END, FREE_SPEED = 20.5, 21., .060
RETURN_END = 21.
FREE_WINDOW = (21., 25.5)
CONTACT_HOLD_WINDOW = (12., 15.)
HELD_WINDOW = ()
PLATEAU_WINDOWS = (CONTACT_HOLD_WINDOW,)
MOTION_WINDOWS = ((21., 25.5, FREE_SPEED),)
PHASES = (0., 1., 10., 15.5, 16., 20.5, 21., 26.)
C_LOADING_DIRECTION, C_RELEASE_DIRECTION = -1, 1
EXPECTED_PREZERO_MOTION_DIRECTION = 1
RELEASE_KIND = 'moving'
RELEASE_WINDOW = (25.55, 25.9)
PROFILE_ID = 'positive_k200_separated_p82_load60_free130_cycle26_v1'
PROTOCOL = 'fixed_positive_k200_separated_complete26_v1'
FACE = 'positive_k200_separated_complete26'
NOMINAL_SPEED_MAX = max(1.875 * (ENTRY_MAX + FIRST_EXTRA) / 9., FREE_SPEED)


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def smooth(x):
    x = min(1., max(0., x))
    return x*x*x*(10.-15.*x+6.*x*x)


def integrated_edge(x):
    x = min(1., max(0., x))
    return x**4*(2.5-3.*x+x*x)


def valid_clearance(clearance):
    if not finite(clearance) or not ENTRY_MIN <= clearance <= ENTRY_MAX:
        raise ValueError('Fresh 195..205 mrad upper-face entry required')


def displacement(t, clearance):
    valid_clearance(clearance)
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Finite 26 s source time required')
    held = clearance + FIRST_EXTRA
    if t <= APPROACH_END:
        return -held*smooth((t-APPROACH_START)/(APPROACH_END-APPROACH_START))
    if t <= WITHDRAW_START:
        return -held
    dt = t-WITHDRAW_START
    travel = (WITHDRAW_EDGE*integrated_edge(dt/WITHDRAW_EDGE)
              if dt < WITHDRAW_EDGE else dt-WITHDRAW_EDGE/2)
    extra_dt = max(0., t-FREE_RAMP_START)
    ramp = FREE_RAMP_END-FREE_RAMP_START
    extra = (ramp*integrated_edge(extra_dt/ramp)
             if extra_dt < ramp else extra_dt-ramp/2)
    return -held+WITHDRAW_SPEED*travel+(FREE_SPEED-WITHDRAW_SPEED)*extra


def damping_code(index):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite 500 Hz index required')
    return D_CODE


def target_at(index, anchor, clearance):
    damping_code(index)
    if type(anchor) is not int or not 0 <= anchor < 65535:
        raise ValueError('Native integer anchor required')
    code = anchor+round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('Native position headroom unavailable')
    return dict(mode=1, position=(code+.5)*POSITION_BIN-12.5, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def physical_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Known axis and finite origin required')
    if axis == 2:
        return max(origin-TRAVEL, LOWER+MIN_CLEARANCE), min(origin+TRAVEL, UPPER+PENETRATION_LIMIT)
    return origin-TRAVEL, origin+TRAVEL


def physical_sample(axis, position, origin, velocity):
    low, high = physical_bounds(axis, origin)
    if not finite(position) or not low <= position <= high:
        raise ValueError('Full-cycle spatial bound exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Original speed bound exceeded')
    if axis == 2 and min(position-LOWER, UPPER-position) < .03 and abs(velocity) > .20:
        raise ValueError('B near-face speed exceeds .20 rad/s')


position_bounds, check_sample = physical_bounds, physical_sample


def entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite absolute positions required')
    gap = UPPER-positions[2]
    valid_clearance(gap)
    bounds = {a: physical_bounds(a, p) for a, p in positions.items()}
    for axis in (1, 3):
        if not -12.5+POSITION_BIN <= bounds[axis][0] < bounds[axis][1] <= 12.5-POSITION_BIN:
            raise ValueError('Native headroom unavailable')
    extrema = [-(gap+FIRST_EXTRA), displacement(DURATION, gap)]
    if max(abs(v) for v in extrema)+2*POSITION_BIN >= TRAVEL:
        raise ValueError('Command excursion lacks original travel headroom')
    return dict(spatial_bounds=bounds, profile_id=PROFILE_ID, protocol=PROTOCOL,
        release_face=FACE, clearance=gap, lower_clearance=positions[2]-LOWER,
        upper_clearance=gap, clearance_is_not_first_touch=True, duration=DURATION,
        additional_loading=FIRST_EXTRA, return_end=RETURN_END,
        source_direction_C=-1, intended_loading_direction_A_B=1,
        intended_final_direction_A_B=-1, commanded_C_extrema=extrema,
        maximum_command_excursion=max(abs(v) for v in extrema),
        nominal_command_speed_max=NOMINAL_SPEED_MAX, requested_A_stroke=.27,
        free_response_window=list(FREE_WINDOW), held_before_release_window=None,
        contact_hold_window=list(CONTACT_HOLD_WINDOW),
        plateau_windows=[list(v) for v in PLATEAU_WINDOWS],
        stationary_command_segments=[[APPROACH_END, WITHDRAW_START]],
        free_motion_windows=[list(v) for v in MOTION_WINDOWS],
        release_kind='causal_moving_withdrawal', actual_pre_release_motion_direction=1,
        source_position_gain_code=P_CODE, source_damping_codes=[D_CODE],
        local_penetration_limit=PENETRATION_LIMIT, contact_proven=False,
        free_proven=False, actual_motion_proven=False, hardware_admission=False)
