"""Two long low-speed loader legs to resolve reversal lost motion; no I/O.

The measured envelope and protection limits are unchanged. Commanded movement
is not evidence of actual master movement. The second leg runs into withdrawal.
"""
import free_bidirectional_finite26 as geometry
from free_speed_sweep import leg_position, integrated_edge, finite, POSITION_BIN

DURATION = 26.
P_CODE, D_CODE = 82, 1638
LOWER, UPPER = geometry.LOWER, geometry.UPPER
RESERVE = .15
FIRST_START, FIRST_DURATION, RATE = 1., 5.5, .02
SECOND_START, EDGE = 16.875, .25
PROTOCOL = 'fixed_free_longstroke_finite26_v1'
FACE = 'free_longstroke_finite26'
PHASES = (0., 1., 1.25, 6.25, 6.5, SECOND_START, 17.125, 26.)
PLATEAU_WINDOWS = ((7., 10.), (12., 15.))
# Whole constant-speed legs retain take-up/stalled intervals in their scores.
MOTION_WINDOWS = ((1.5, 6., .02), (17.5, 25.5, -.02))
# Additional prospective settled-input windows; never replace whole-leg scores.
SETTLED_MOTION_WINDOWS = ((3.5, 6., .02), (22., 25.5, -.02))
C_RELEASE_DIRECTION = 1
NOMINAL_SPEED_MAX = RATE
physical_bounds = geometry.physical_bounds
position_bounds = physical_bounds
physical_sample = geometry.physical_sample
check_sample = physical_sample
physical_entry = geometry.physical_entry


def displacement(t, clearance=None):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite longstroke input')
    first = -leg_position(t - FIRST_START, FIRST_DURATION, RATE)
    elapsed = max(0., t - SECOND_START)
    second = RATE * (EDGE * integrated_edge(elapsed / EDGE)
                     if elapsed < EDGE else elapsed - EDGE / 2.)
    return first + second


def damping_code(index):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite 500 Hz index required')
    return D_CODE


def target_at(index, anchor, clearance=None):
    damping_code(index)
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native C anchor required')
    code = anchor + round(displacement(index / 500.) / POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5 + (code + .5) * POSITION_BIN,
                velocity=0., kp=(P_CODE + .5) * 500 / 4095,
                kd=(D_CODE + .5) * 5 / 4095, torque=0.)


def entry(positions):
    result = physical_entry(positions)
    result.update(clearance=positions[2]-LOWER, duration=DURATION,
                  commanded_C_extrema=[-.105, .075],
                  nominal_command_speed_max=RATE, release_face=FACE,
                  source_direction_C=1, intended_final_direction_A_B=-1,
                  free_surface_reserve=RESERVE, source_damping_codes=[D_CODE],
                  contact_proven=False, free_proven=False,
                  actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result
