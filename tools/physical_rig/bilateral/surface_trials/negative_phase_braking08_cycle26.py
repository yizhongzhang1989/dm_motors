"""Prospective C fixture input with loading D164 and departure D655.

The exact K20 private lifecycle passed normal26+5 and source interruption.
C's identified native-loop model covers Kd0..0.8; D655 decodes to0.799756.
This is a fixture setting, not either user-adjustable AB damping control.
Physical contact, normal release and usability still require hardware testing.
"""
import negative_near_two_plateau_cycle26 as base
from positive_two_plateau_cycle26 import smooth

PROTOCOL = 'fixed_negative_phase_damping08_cycle26_v1'
FACE = 'negative_phase_damping_cycle26'
LOADING_D_CODE = 164
BRAKING_D_CODE = 655
DAMPING_START = 18.
DAMPING_END = 18.5
DURATION = base.DURATION
PHASES = base.PHASES
PLATEAU_WINDOWS = base.PLATEAU_WINDOWS
MOTION_WINDOWS = base.MOTION_WINDOWS
C_RELEASE_DIRECTION = base.C_RELEASE_DIRECTION


def damping_code(index):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite 500 Hz index required')
    fraction = smooth((index / 500. - DAMPING_START) /
                      (DAMPING_END - DAMPING_START))
    return LOADING_D_CODE + round((BRAKING_D_CODE - LOADING_D_CODE) * fraction)


def target_at(index, anchor, clearance):
    target = base.target_at(index, anchor, clearance)
    target['kd'] = (damping_code(index) + .5) * 5 / 4095
    return target


def entry(positions):
    result = base.entry(positions)
    result.update(release_face=FACE, source_damping_codes=[LOADING_D_CODE, BRAKING_D_CODE],
                  damping_transition_s=[DAMPING_START, DAMPING_END],
                  hardware_admission=False, closed_loop_qualification=False)
    return result


physical_bounds = base.physical_bounds
physical_sample = base.physical_sample
physical_entry = base.physical_entry
displacement = base.displacement

# Preserve the physical geometry API for future fresh hardware binding.
POSITION_BIN = base.POSITION_BIN
TRAVEL = base.TRAVEL
position_bounds = base.position_bounds
check_sample = base.check_sample
