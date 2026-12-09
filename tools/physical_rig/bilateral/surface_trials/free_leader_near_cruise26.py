"""Same cruise input with upper entry derived from its unchanged physical bounds."""
from free_upper_cruise26 import (
    LOWER, UPPER, POSITION_BIN, finite, ENTRY_ARITHMETIC_EPSILON,
    DURATION, TRAVEL, LOCAL_TRAVEL, PHASES, P_CODE, D_CODE,
    REFERENCE_TRAVEL, REFERENCE_SPEED, RAMP_DURATION,
    FREE_CLEARANCE, UPPER_RESERVE, physical_bounds, physical_sample,
    position_bounds, check_sample,
)
from free_leader_cruise26 import (
    MIN_DISPLACEMENT, MAX_DISPLACEMENT, NOMINAL_SPEED_MAX,
    C_RELEASE_DIRECTION, MOTION_WINDOWS, PLATEAU_WINDOWS, HELD_WINDOW,
    FACE, PROTOCOL,
)
ENTRY_UPPER_CLEARANCE = TRAVEL + UPPER_RESERVE + 2*POSITION_BIN


def displacement(t, clearance):
    if (not finite(t) or not 0<=t<=DURATION or not finite(clearance)
            or not .06-ENTRY_ARITHMETIC_EPSILON<=clearance
            <=UPPER-LOWER-ENTRY_UPPER_CLEARANCE+ENTRY_ARITHMETIC_EPSILON):
        raise ValueError('Entry requires unchanged stroke plus surface and two-code reserves')
    if t<=1.:return 0.
    if t<5.:
        u=(t-1.)/RAMP_DURATION
        return -REFERENCE_SPEED*RAMP_DURATION*(u**3-.5*u**4)
    if t<19.:return -REFERENCE_SPEED*(2.+t-5.)
    if t<23.:
        u=(t-19.)/RAMP_DURATION
        return -REFERENCE_SPEED*(16.+RAMP_DURATION*(u-u**3+.5*u**4))
    return -REFERENCE_TRAVEL


def target_at(index, anchor, clearance):
    if type(index)is not int or not 0<=index<=13000 or type(anchor)is not int:
        raise ValueError('Exact26s/500Hz index and native anchor required')
    code=anchor+round(displacement(index/500.,clearance)/POSITION_BIN)
    if not 0<=code<65535:raise ValueError('C native range exceeded')
    return dict(mode=1,position=-12.5+(code+.5)*POSITION_BIN,velocity=0.,
                kp=(P_CODE+.5)*500/4095,kd=(D_CODE+.5)*5/4095,torque=0.)


def entry(positions):
    if set(positions)!={1,2,3}or not all(finite(v)for v in positions.values()):
        raise ValueError('Three finite positions required')
    clearance=positions[2]-LOWER;displacement(DURATION,clearance)
    bounds={a:position_bounds(a,p)for a,p in positions.items()}
    for a in(1,3):
        if not -12.5+POSITION_BIN<=bounds[a][0]<bounds[a][1]<=12.5-POSITION_BIN:
            raise ValueError('A/C native headroom unavailable')
    return dict(clearance=clearance,upper_clearance=UPPER-positions[2],duration=DURATION,
                spatial_bounds=bounds,commanded_C_extrema=[-REFERENCE_TRAVEL,0.],
                outward_hold=-REFERENCE_TRAVEL,nominal_command_speed_max=REFERENCE_SPEED,
                nominal_command_acceleration_max=1.5*REFERENCE_SPEED/RAMP_DURATION,
                local_penetration_limit=.05,active_free_clearance=.05,upper_free_reserve=.15,
                derived_upper_entry=ENTRY_UPPER_CLEARANCE,release_face=FACE,
                source_direction_C=-1,intended_direction_A_B=1,held_free_positioning_only=True,
                hardware_admission=False,contact_proven=False,free_motion_proven=False,
                target_excursion_is_not_actual_travel=True)
