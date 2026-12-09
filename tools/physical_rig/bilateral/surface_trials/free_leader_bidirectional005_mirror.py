"""Sign mirror of the recorded005 input in a bounded .4rad free envelope.

No motor I/O. Actual motion and release direction require separate evidence.
"""
from free_bidirectional_005 import (
    displacement as original_displacement, PHASES, PLATEAU_WINDOWS,
    MOTION_WINDOWS as ORIGINAL_WINDOWS, NOMINAL_SPEED_MAX,
    P_CODE, D_CODE, DURATION,
)
from positive_departure_free26 import (
    LOWER, UPPER, POSITION_BIN, finite, physical_entry as old_physical_entry,
    physical_bounds as old_bounds,
)
TRAVEL = LOCAL_TRAVEL = .4
RESERVE = .15
MIN_DISPLACEMENT, MAX_DISPLACEMENT = 0., .33125
C_RELEASE_DIRECTION = 1
MOTION_WINDOWS = tuple((lo, hi, -rate) for lo, hi, rate in ORIGINAL_WINDOWS)
FACE = 'free_bidirectional005_mirror_current'
PROTOCOL = 'fixed_free_bidirectional005_mirror_current_v1'


def physical_bounds(axis, origin):
    lo, hi = old_bounds(axis, origin)
    lo, hi = max(lo, origin-TRAVEL), min(hi, origin+TRAVEL)
    return (max(lo, LOWER+RESERVE), min(hi, UPPER-RESERVE)) if axis == 2 else (lo, hi)


def physical_sample(axis, position, origin, velocity):
    lo, hi = physical_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('Mirrored free stroke spatial boundary exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Original .5rad/s speed exceeded')


position_bounds = physical_bounds
check_sample = physical_sample


def physical_entry(positions):
    old_physical_entry(positions)
    if not LOWER+RESERVE+POSITION_BIN <= positions[2] <= UPPER-RESERVE-POSITION_BIN:
        raise ValueError('Free surface reserve unavailable')
    return dict(spatial_bounds={a:physical_bounds(a,p)for a,p in positions.items()},hardware_admission=False)


def entry(positions):
    result=physical_entry(positions)
    clearance=UPPER-positions[2]
    if min(clearance,positions[2]-LOWER) < TRAVEL+RESERVE+POSITION_BIN:
        raise ValueError('Full .4rad envelope must remain free')
    result.update(clearance=clearance,upper_clearance=clearance,duration=DURATION,
                  commanded_C_extrema=[MIN_DISPLACEMENT,MAX_DISPLACEMENT],
                  nominal_command_speed_max=NOMINAL_SPEED_MAX,free_surface_reserve=RESERVE,
                  release_face=FACE,source_direction_C=C_RELEASE_DIRECTION,
                  intended_direction_A_B=-C_RELEASE_DIRECTION,
                  contact_proven=False,free_proven=False,actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result


def displacement(t, clearance):
    if not finite(clearance) or clearance < TRAVEL+RESERVE+POSITION_BIN:
        raise ValueError('Bound free entry required')
    return -original_displacement(t)


def target_at(index, anchor, clearance):
    if type(index)is not int or not 0<=index<=13000:
        raise ValueError('Exact finite500Hz index required')
    if type(anchor)is not int or not 0<=anchor<=65535:
        raise ValueError('Native anchor required')
    code=anchor+round(displacement(index/500.,clearance)/POSITION_BIN)
    if not 0<=code<65535:raise ValueError('Native position range exceeded')
    return dict(mode=1,position=-12.5+(code+.5)*POSITION_BIN,velocity=0.,
                kp=(P_CODE+.5)*500/4095,kd=(D_CODE+.5)*5/4095,torque=0.)
