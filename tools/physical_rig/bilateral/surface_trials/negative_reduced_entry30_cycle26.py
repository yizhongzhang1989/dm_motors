"""Two-level reduced contact and withdrawal from the measured lower-face entry.

Keep the existing physical envelope, source gains, 26 s endpoint and guards.
Retain AB615 reduced loading after its full normal protocol. Entry extends to .30 rad with the same travel/penetration/speed guards and a geometry-dependent source speed bound.
Commanded penetration is not actual B penetration or proof of contact.
"""
import negative_stepped_entry30_cycle26 as prior
from positive_two_plateau_cycle26 import smooth
from free_speed_sweep import integrated_edge, finite, POSITION_BIN

DURATION = prior.DURATION
P_CODE, D_CODE = prior.P_CODE, prior.D_CODE
LOWER, UPPER = prior.LOWER, prior.UPPER
LOCAL_TRAVEL, TRAVEL = prior.LOCAL_TRAVEL, prior.TRAVEL
PENETRATION_LIMIT = prior.PENETRATION_LIMIT
physical_bounds = prior.physical_bounds
position_bounds = physical_bounds
physical_sample = prior.physical_sample
check_sample = physical_sample
physical_entry = prior.physical_entry
damping_code = prior.damping_code
ENTRY_MIN, ENTRY_MAX = 0., .30
FIRST_EXTRA, EXTRA = .040, .004
STEP_START, STEP_END = 12., 14.
WITHDRAW_START, WITHDRAW_EDGE, WITHDRAW_SPEED = 18., .5, .04
PHASES = (0., 1., 10., 12., 14., 18., 18.5, 26.)
PLATEAU_WINDOWS = ((10.5, 12.), (14.5, 18.))
MOTION_WINDOWS = ((24., 25.5, -.04),)
NOMINAL_SPEED_MAX = max(1.875 * (ENTRY_MAX + FIRST_EXTRA) / 9., .04)
C_RELEASE_DIRECTION = -1
FACE = 'negative_reduced_entry30_cycle26'
PROTOCOL = 'fixed_negative_reduced_entry30_cycle26_v1'


def valid_clearance(clearance):
    if not finite(clearance) or not ENTRY_MIN-1e-12 <= clearance <= ENTRY_MAX+1e-12:
        raise ValueError('Measured lower-face near entry must be 0 to .30 rad')


def displacement(t, clearance):
    valid_clearance(clearance)
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite contact input')
    first = clearance + FIRST_EXTRA
    if t <= 10.:
        base = first * smooth((t-1.)/9.)
    elif t <= WITHDRAW_START:
        base = first
    else:
        elapsed = t-WITHDRAW_START
        travel = (WITHDRAW_EDGE*integrated_edge(elapsed/WITHDRAW_EDGE)
                  if elapsed < WITHDRAW_EDGE else elapsed-WITHDRAW_EDGE/2)
        base = first-WITHDRAW_SPEED*travel
    return base + EXTRA*smooth((t-STEP_START)/(STEP_END-STEP_START))


def target_at(index, anchor, clearance):
    damping_code(index)
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native C anchor required')
    code = anchor + round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def entry(positions):
    result = physical_entry(positions)
    clearance = positions[2]-LOWER
    valid_clearance(clearance)
    high, end = clearance+FIRST_EXTRA+EXTRA, displacement(DURATION, clearance)
    if max(abs(high), abs(end))+POSITION_BIN >= LOCAL_TRAVEL:
        raise ValueError('Input lacks original local headroom')
    result.update(clearance=clearance, lower_clearance=clearance,
                  duration=DURATION, release_face=FACE,
                  commanded_C_extrema=[min(0., end), high],
                  first_plateau=clearance+FIRST_EXTRA, second_plateau=high,
                  plateau_windows=[list(v) for v in PLATEAU_WINDOWS],
                  stationary_command_segments=[[10.,12.],[14.,18.]],
                  extra_step_rad=EXTRA, extra_step_window_s=[12.,14.],
                  nominal_command_speed_max=max(1.875 * (clearance + FIRST_EXTRA) / 9., .04),
                  source_direction_C=-1, intended_final_direction_A_B=1,
                  local_penetration_limit=PENETRATION_LIMIT,
                  source_damping_codes=[D_CODE],
                  contact_proven=False, free_proven=False,
                  actual_motion_proven=False, stiffness_slope_identifiable=False,
                  target_excursion_is_not_actual_travel=True,
                  hardware_admission=False)
    return result
