"""AB689 loading waveform followed by the original350mrad withdrawal.

Require the independently registered near-face entry. Reusing the loading
waveform does not qualify the earlier internal hold or a new complete cycle.
Original physical limits and source prepublication guard remain mandatory.
"""
import positive_k200_near_single_hold26_damped as held
from positive_full_cycle35_p164 import (
    LOWER, UPPER, POSITION_BIN, finite, ramp_integral, physical_bounds,
    physical_sample, physical_entry, position_bounds, check_sample,
)
from held_contact_entry import assess as assess_entry

DURATION = 26.
TRAVEL = LOCAL_TRAVEL = .4
ENTRY_MIN, ENTRY_MAX = POSITION_BIN, .0013351644269050666
PENETRATION_LIMIT, MIN_CLEARANCE = .05, .15
P_CODE, D_CODE = 82, 1638
PHASES = (0., 1., 9., 15., 16., 26.)
PLATEAU_WINDOWS = ((11.5, 14.5),)
MOTION_WINDOWS = ((23., 25.5, 1),)
C_APPROACH_DIRECTION, C_RELEASE_DIRECTION = -1, 1
WITHDRAWAL, WITHDRAWAL_SPEED = .350, .350/10.5
FACE = 'positive_registered_hold_departure'
PROTOCOL = 'fixed_positive_registered_hold_departure26_D2_P82_withdraw35_v1'


def displacement(t, clearance):
    if (not finite(t) or not 0 <= t <= DURATION or not finite(clearance) or
            not ENTRY_MIN-1e-12 <= clearance <= ENTRY_MAX+1e-12):
        raise ValueError('Registered near entry and finite26s required')
    if t <= 15.:
        return held.displacement(t, clearance)
    plateau = held.displacement(15., clearance)
    if t < 16.:
        return plateau+WITHDRAWAL_SPEED*ramp_integral(t-15.)
    return plateau+WITHDRAWAL_SPEED*(t-15.5)


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000 or type(anchor) is not int:
        raise ValueError('Exact26s/500Hz index and native anchor required')
    code = anchor+round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def entry(positions):
    result = physical_entry(positions)
    setup = assess_entry(positions[2], native_loaded_region=[-328.9929827473862,
                         -328.98993094300687], nominal_positive_face=UPPER)
    if not setup['geometry_ready']:
        raise ValueError('Independent registered held-entry geometry required')
    gap = UPPER-positions[2]
    low, high = displacement(15., gap), displacement(26., gap)
    maximum = max(abs(low), abs(high))
    if maximum+2*POSITION_BIN >= TRAVEL:
        raise ValueError('Original travel headroom unavailable')
    result.update(clearance=gap, upper_clearance=gap, duration=DURATION,
                  commanded_C_extrema=[low, max(0., high)],
                  maximum_command_excursion=maximum,
                  nominal_command_speed_max=max(1.875*(gap+.040)/8., WITHDRAWAL_SPEED),
                  source_direction_C=1, approach_direction_C=-1,
                  intended_final_direction_A_B=-1, local_penetration_limit=.05,
                  release_face=FACE, plateau_windows=[[11.5,14.5]],
                  held_before_release_window=None, motion_before_release_window=[25.5,26.],
                  free_response_window=[23.,25.5], requested_A_stroke=2.5*WITHDRAWAL_SPEED,
                  original_global_native_travel_guard=.4,
                  registered_entry=setup, contact_proven=False, free_proven=False,
                  actual_motion_proven=False, target_excursion_is_not_actual_travel=True)
    return result
