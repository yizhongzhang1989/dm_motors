"""One inward free leg toward contact entry, with unchanged measured limits.

AB587 completed its bidirectional input but returned only about 0.016 rad in
B's coordinate. This profile removes the outward leg and requests 0.095 rad
of positive C travel at 0.02 rad/s. Actual travel, free separation and endpoint
entry still require measurement. No hardware I/O or admission is provided.
"""
import free_bidirectional_finite26 as geometry
from free_speed_sweep import integrated_edge, finite, POSITION_BIN

DURATION = 26.
START, EDGE, RATE = 21.125, .25, .02
P_CODE, D_CODE = 82, 1638
LOWER, UPPER, RESERVE = geometry.LOWER, geometry.UPPER, geometry.RESERVE
PROTOCOL = 'fixed_free_inward_reentry26_v1'
FACE = 'free_inward_reentry26'
PHASES = (0., START, START + EDGE, DURATION)
PLATEAU_WINDOWS = ((7., 10.), (12., 15.))
MOTION_WINDOWS = ((21.8, 25.5, -.02),)
SETTLED_MOTION_WINDOWS = ((23.5, 25.5, -.02),)
C_RELEASE_DIRECTION = 1
NOMINAL_SPEED_MAX = RATE
physical_bounds = geometry.physical_bounds
position_bounds = physical_bounds
physical_sample = geometry.physical_sample
check_sample = physical_sample
physical_entry = geometry.physical_entry
damping_code = geometry.damping_code


def displacement(t, clearance=None):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite inward reentry input')
    elapsed = max(0., t - START)
    return RATE * (EDGE * integrated_edge(elapsed / EDGE)
                   if elapsed < EDGE else elapsed - EDGE / 2.)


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
    excursion = displacement(DURATION)
    if excursion + POSITION_BIN >= geometry.INWARD_TRAVEL:
        raise ValueError('Input lacks the original inward travel headroom')
    result.update(clearance=positions[2] - LOWER, duration=DURATION,
                  commanded_C_extrema=[0., excursion],
                  nominal_command_speed_max=RATE, release_face=FACE,
                  source_direction_C=1, intended_final_direction_A_B=-1,
                  free_surface_reserve=RESERVE, source_damping_codes=[D_CODE],
                  hardware_admission=False, contact_proven=False,
                  free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result
