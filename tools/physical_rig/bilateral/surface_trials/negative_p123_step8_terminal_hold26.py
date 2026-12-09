"""Finite held-contact input with higher C position feedback gain.

AB620 left a52mrad C tracking deficit and stopped before the loaded surface
reference. Keep its displacement, damping, endpoint and physical limits;
change position code82 to123 while disabled, before the finite input begins.
This is a tracking hypothesis, not a prediction of contact or new admission.
"""
import negative_step8_terminal_hold26 as prior

LOWER, UPPER, POSITION_BIN = prior.LOWER, prior.UPPER, prior.POSITION_BIN
finite = prior.finite
DURATION = prior.DURATION
ENTRY_MIN, ENTRY_MAX = prior.ENTRY_MIN, prior.ENTRY_MAX
LOCAL_TRAVEL = TRAVEL = prior.LOCAL_TRAVEL
PENETRATION_LIMIT = prior.PENETRATION_LIMIT
P_CODE, D_CODE = 123, prior.D_CODE
FIRST_EXTRA, EXTRA = prior.FIRST_EXTRA, prior.EXTRA
PHASES, PLATEAU_WINDOWS = prior.PHASES, prior.PLATEAU_WINDOWS
HELD_WINDOW, MOTION_WINDOWS = prior.HELD_WINDOW, prior.MOTION_WINDOWS
FACE = 'negative_p123_step8_terminal_hold26'
PROTOCOL = 'fixed_negative_p123_step8_terminal_hold26_v1'
C_LOADING_DIRECTION = C_RELEASE_DIRECTION = 1
NOMINAL_SPEED_MAX = prior.NOMINAL_SPEED_MAX
physical_bounds = position_bounds = prior.physical_bounds
physical_sample = check_sample = prior.physical_sample
physical_entry = prior.physical_entry
valid_clearance = prior.valid_clearance
damping_code = prior.damping_code
displacement = prior.displacement


def target_at(index, anchor, clearance):
    target = prior.target_at(index, anchor, clearance)
    return dict(target, kp=(P_CODE+.5)*500/4095)


def entry(positions):
    result = prior.entry(positions)
    result.update(release_face=FACE, source_position_gain_code=P_CODE,
                  source_position_gain_Nm_per_rad=P_CODE*500/4095,
                  source_gain_changed_before_enable=True,
                  contact_proven=False, hardware_admission=False)
    return result
