"""Finite local contact cycle for the current K20 family; no motor I/O.

Two four-second commanded holds precede reversal and a moving withdrawal.
Reference penetration is an input, not proof of contact or achieved load.
Actual sample guards retain .4 rad travel, .5 rad/s global speed and the
existing .20 rad/s near-face speed limit. Contact explicitly permits the
existing .05 rad positive-face penetration envelope.
"""
from positive_contact26 import LOWER, UPPER, POSITION_BIN, finite, smooth
from free_speed_sweep import integrated_edge

DURATION = 26.
TRAVEL = LOCAL_TRAVEL = .4
ENTRY_MIN, ENTRY_MAX = .15, .25
P_CODE, D_CODE = 82, 1638
PENETRATION_LIMIT = .05
FIRST_EXTRA, SECOND_EXTRA = .050, .065
WITHDRAW_START, WITHDRAW_EDGE, WITHDRAW_SPEED = 20., .5, .05
PHASES = (0., 1., 10., 14., 16., 20., 20.5, 26.)
PLATEAU_WINDOWS = ((11., 14.), (17., 20.))
MOTION_WINDOWS = ((24., 25.5, .05),)
FACE = 'positive_two_plateau_cycle26'
PROTOCOL = 'fixed_positive_two_plateau_cycle26_v1'
C_RELEASE_DIRECTION = 1
NOMINAL_SPEED_MAX = max(1.875 * (ENTRY_MAX + FIRST_EXTRA) / 9., .05)


def valid_clearance(clearance):
    if not finite(clearance) or not ENTRY_MIN - 1e-12 <= clearance <= ENTRY_MAX + 1e-12:
        raise ValueError('Measured positive-face clearance must be .15 to .25 rad')


def displacement(t, clearance):
    valid_clearance(clearance)
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite 26 second cycle')
    first = clearance + FIRST_EXTRA
    second = clearance + SECOND_EXTRA
    if t <= 10.:
        return -first * smooth((t - 1.) / 9.)
    if t <= 14.:
        return -first
    if t <= 16.:
        return -(first + (SECOND_EXTRA - FIRST_EXTRA) * smooth((t - 14.) / 2.))
    if t <= WITHDRAW_START:
        return -second
    elapsed = t - WITHDRAW_START
    travel = (WITHDRAW_EDGE * integrated_edge(elapsed / WITHDRAW_EDGE)
              if elapsed < WITHDRAW_EDGE else elapsed - WITHDRAW_EDGE / 2)
    return -second + WITHDRAW_SPEED * travel


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite 500 Hz index required')
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native anchor required')
    code = anchor + round(displacement(index / 500., clearance) / POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native position range exceeded')
    return dict(mode=1, position=-12.5 + (code + .5) * POSITION_BIN, velocity=0.,
                kp=(P_CODE + .5) * 500 / 4095, kd=(D_CODE + .5) * 5 / 4095,
                torque=0.)


def physical_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Finite origin and known axis required')
    lo, hi = origin - LOCAL_TRAVEL, origin + LOCAL_TRAVEL
    if axis == 2:
        return max(lo, LOWER + .15), min(hi, UPPER + PENETRATION_LIMIT)
    return lo, hi


def physical_sample(axis, position, origin, velocity):
    lo, hi = physical_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('Local contact spatial boundary exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Original global speed limit exceeded')
    if axis == 2 and min(position - LOWER, UPPER - position) < .03 and abs(velocity) > .20:
        raise ValueError('Original near-face speed limit exceeded')


position_bounds = physical_bounds
check_sample = physical_sample


def physical_entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current positions required')
    bounds = {a: physical_bounds(a, q) for a, q in positions.items()}
    for axis in (1, 3):
        if not -12.5 + POSITION_BIN <= bounds[axis][0] < bounds[axis][1] <= 12.5 - POSITION_BIN:
            raise ValueError('A/C native headroom unavailable')
    if not LOWER + .15 + POSITION_BIN <= positions[2] <= UPPER + PENETRATION_LIMIT - POSITION_BIN:
        raise ValueError('B disabled geometry outside original contact envelope')
    return dict(spatial_bounds=bounds, hardware_admission=False)


def entry(positions):
    result = physical_entry(positions)
    clearance = UPPER - positions[2]
    valid_clearance(clearance)
    first, second = -(clearance + FIRST_EXTRA), -(clearance + SECOND_EXTRA)
    end = displacement(DURATION, clearance)
    if max(abs(second), abs(end)) + POSITION_BIN >= LOCAL_TRAVEL:
        raise ValueError('Command excursion lacks local headroom')
    result.update(clearance=clearance, upper_clearance=clearance, duration=DURATION,
                  commanded_C_extrema=[min(second, end, 0.), max(second, end, 0.)],
                  first_plateau=first, second_plateau=second,
                  nominal_command_speed_max=max(1.875 * (clearance + FIRST_EXTRA) / 9., .05),
                  local_penetration_limit=PENETRATION_LIMIT, release_face=FACE,
                  source_direction_C=1, intended_final_direction_A_B=-1,
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result
