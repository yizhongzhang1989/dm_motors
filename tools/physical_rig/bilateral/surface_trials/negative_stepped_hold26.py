"""Bounded extra loading within the existing lower-face contact envelope.

Retain the executed eight-second contact profile and fixed C damping. Add
0.008 rad smoothly from 12 to 14 seconds, then retain that offset through
departure. Actual contact, load contrast and stiffness remain measurements.
"""
import negative_hold8_damped_cycle26 as baseline
from positive_two_plateau_cycle26 import smooth
from free_speed_sweep import finite, POSITION_BIN

DURATION = baseline.DURATION
P_CODE, D_CODE = baseline.P_CODE, baseline.D_CODE
LOWER, UPPER = baseline.LOWER, baseline.UPPER
LOCAL_TRAVEL, TRAVEL = baseline.LOCAL_TRAVEL, baseline.TRAVEL
PENETRATION_LIMIT = baseline.PENETRATION_LIMIT
ENTRY_MIN, ENTRY_MAX = baseline.ENTRY_MIN, baseline.ENTRY_MAX
STEP_START, STEP_END, EXTRA = 12., 14., .008
PROTOCOL = 'fixed_negative_stepped_hold26_v1'
FACE = 'negative_stepped_hold26'
C_RELEASE_DIRECTION = -1
PHASES = (0., 1., 10., STEP_START, STEP_END, 18., 18.5, 26.)
PLATEAU_WINDOWS = ((10.5, 12.), (14.5, 18.))
MOTION_WINDOWS = baseline.MOTION_WINDOWS
NOMINAL_SPEED_MAX = baseline.NOMINAL_SPEED_MAX
physical_bounds = baseline.physical_bounds
position_bounds = physical_bounds
physical_sample = baseline.physical_sample
check_sample = physical_sample
physical_entry = baseline.physical_entry
valid_clearance = baseline.valid_clearance
damping_code = baseline.damping_code


def displacement(t, clearance):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite stepped contact input')
    return baseline.displacement(t, clearance) + EXTRA * smooth(
        (t - STEP_START) / (STEP_END - STEP_START))


def target_at(index, anchor, clearance):
    damping_code(index)
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native C anchor required')
    code = anchor + round(displacement(index / 500., clearance) / POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5 + (code + .5) * POSITION_BIN,
                velocity=0., kp=(P_CODE + .5) * 500 / 4095,
                kd=(D_CODE + .5) * 5 / 4095, torque=0.)


def entry(positions):
    result = baseline.entry(positions)
    clearance = result['clearance']
    high = baseline.displacement(14., clearance) + EXTRA
    end = displacement(DURATION, clearance)
    if max(abs(high), abs(end)) + POSITION_BIN >= LOCAL_TRAVEL:
        raise ValueError('Stepped input lacks original local headroom')
    result.update(release_face=FACE, commanded_C_extrema=[min(0., end), high],
                  plateau_windows=[list(v) for v in PLATEAU_WINDOWS],
                  hold_duration=6., loaded_interval_duration=8.,
                  stationary_command_segments=[[10., 12.], [14., 18.]],
                  second_plateau=high, extra_step_rad=EXTRA,
                  extra_step_window_s=[STEP_START, STEP_END],
                  stiffness_slope_identifiable=False,
                  actual_load_contrast_proven=False, hardware_admission=False)
    return result
