"""Finite unloaded startup/steady/stop-and-reverse input; no motor I/O.

Identical C commands are used with active bilateral control and disabled A/B.
The three evaluation windows fit inside finite independent passive-A read
sessions. Actual coverage, motion and free space remain required.
This input does not establish instantaneous reversal or contact release.
"""
from free_speed_sweep import leg_position, finite
from free_leader_bidirectional005_clipped import (
    LOWER, UPPER, POSITION_BIN, TRAVEL, LOCAL_TRAVEL, RESERVE,
    physical_bounds, physical_sample, physical_entry, valid_clearance,
)

DURATION = 26.
P_CODE, D_CODE = 82, 2457
# Fixed setup return after every burden window. The original passive capture
# ended A/C about64 native codes from entry. This feedforward input is only a
# candidate: actual disabled return must pass before any paired active run.
SETUP_RETURN_START, SETUP_RETURN_RATE, SETUP_RETURN_CODES = 19., -.02, 64
SETUP_RETURN_STROKE = SETUP_RETURN_CODES*POSITION_BIN
SETUP_RETURN_DURATION = SETUP_RETURN_STROKE/abs(SETUP_RETURN_RATE)+.25
STARTUP_START, STARTUP_DURATION, STARTUP_STROKE = .5, 1.4, .0625
# Preserve the first leg's stroke and complete both ramps within its measured
# window. This is external input timing, not a bilateral gain change.
STARTUP_RATE = STARTUP_STROKE/(STARTUP_DURATION-.25)
REVERSE_START = 14.
LEGS = ((STARTUP_START, STARTUP_DURATION, STARTUP_RATE), (3., 5., .02),
        (REVERSE_START, 3.4, -.05),
        (SETUP_RETURN_START, SETUP_RETURN_DURATION, SETUP_RETURN_RATE))
PHASES = (0., .5, 1.9, 3., 8., REVERSE_START, 17.4, SETUP_RETURN_START,
          SETUP_RETURN_START+SETUP_RETURN_DURATION, 26.)
MIN_DISPLACEMENT, MAX_DISPLACEMENT = -SETUP_RETURN_STROKE, .1575
NOMINAL_SPEED_MAX = STARTUP_RATE
FACE = 'free_burden_start_reverse26'
PROTOCOL = 'fixed_free_burden_start_reverse26_v1'
PROFILE_ID = 'p82_d3_free_start_reverse26_v4'
position_bounds, check_sample = physical_bounds, physical_sample

# Source GO is the origin; neither fitted clock shifts nor fitted pose shifts.
# Early startup includes the complete first acceleration. Reversal follows an
# unloaded dwell and includes the complete opposite acceleration, not an
# abrupt velocity sign change. The remaining full trace stays in the audit.
BURDEN_WINDOWS = (
    ('startup', 0., 1.9, 1),
    ('steady', 4.6, 6.4, 1),
    ('stop_and_reverse', 14., 16., -1),
)
PRECONDITION_WINDOWS = ((0., .4), (13.4, 13.9))
FINAL_REST_WINDOW = (23.1, 24.9)
PASSIVE_OBSERVATION_WINDOWS = ((0., 2.05), (4.5, 6.5), (14., 16.), (23., 25.))


def displacement(t, clearance):
    valid_clearance(clearance)
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Finite source time in 0..26s required')
    return sum(leg_position(t-start, duration, rate)
               for start, duration, rate in LEGS)


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact 500Hz/26s source index required')
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native position code required')
    code = anchor + round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('Native position range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def entry(positions):
    result = physical_entry(positions)
    clearance = UPPER-positions[2]
    # The complete requested C stroke must fit its existing raw travel box.
    for axis, offsets in ((3, (MIN_DISPLACEMENT, MAX_DISPLACEMENT)),
                          (1, (-MAX_DISPLACEMENT, -MIN_DISPLACEMENT))):
        lo, hi = physical_bounds(axis, positions[axis])
        if not lo+POSITION_BIN <= positions[axis]+offsets[0] <= positions[axis]+offsets[1] <= hi-POSITION_BIN:
            raise ValueError('Requested A/C stroke lacks original geometric headroom')
    result.update(clearance=clearance, duration=DURATION,
                  commanded_C_extrema=[MIN_DISPLACEMENT, MAX_DISPLACEMENT],
                  nominal_command_speed_max=NOMINAL_SPEED_MAX,
                  free_surface_reserve=RESERVE, profile_id=PROFILE_ID,
                  source_endpoint='stationary finite withdrawal',
                  hardware_admission=False, actual_motion_proven=False,
                  direct_loaded_release_qualified=False)
    return result
