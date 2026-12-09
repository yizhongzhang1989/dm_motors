"""One finite cruise transport leg toward the registered positive face.

This is positioning, not contact or usability qualification. Actual travel is
bounded separately from the loader reference; every leg needs a fresh binding.
"""
from contact_k200_load26 import LOWER, UPPER, POSITION_BIN, finite, smooth, ENTRY_ARITHMETIC_EPSILON

DURATION, TRAVEL, LOCAL_TRAVEL = 26., .40, .40
PHASES = (0., 1., 5., 19., 23., 25., 26.)
P_CODE, D_CODE = 82, 164
REFERENCE_TRAVEL = .3375
REFERENCE_SPEED = .01875
RAMP_DURATION = 4.
FREE_CLEARANCE, UPPER_RESERVE, ENTRY_UPPER_CLEARANCE = .05, .15, .65


def displacement(t, clearance):
    if (not finite(t) or not 0 <= t <= DURATION or not finite(clearance)
            or not .06-ENTRY_ARITHMETIC_EPSILON <= clearance
            <= UPPER-LOWER-ENTRY_UPPER_CLEARANCE+ENTRY_ARITHMETIC_EPSILON):
        raise ValueError('Finite26s input, lower60mrad and upper650mrad entry required')
    if t<=1.:return 0.
    if t<5.:
        u=(t-1.)/RAMP_DURATION
        return -REFERENCE_SPEED*RAMP_DURATION*(u**3-.5*u**4)
    if t<19.:return -REFERENCE_SPEED*(2.+t-5.)
    if t<23.:
        u=(t-19.)/RAMP_DURATION
        return -REFERENCE_SPEED*(16.+RAMP_DURATION*(u-u**3+.5*u**4))
    return -REFERENCE_TRAVEL


def reference_velocity(t):
    if not finite(t) or not 0<=t<=DURATION:
        raise ValueError('Finite26s time required')
    if t<=1. or t>=23.:return 0.
    if t<5.:
        u=(t-1.)/RAMP_DURATION
        return -REFERENCE_SPEED*u*u*(3.-2.*u)
    if t<=19.:return -REFERENCE_SPEED
    u=(t-19.)/RAMP_DURATION
    return -REFERENCE_SPEED*(1.-u*u*(3.-2.*u))


def reference_acceleration(t):
    if not finite(t) or not 0<=t<=DURATION:
        raise ValueError('Finite26s time required')
    if 1.<t<5.:
        u=(t-1.)/RAMP_DURATION
        return -REFERENCE_SPEED*6.*u*(1.-u)/RAMP_DURATION
    if 19.<t<23.:
        u=(t-19.)/RAMP_DURATION
        return REFERENCE_SPEED*6.*u*(1.-u)/RAMP_DURATION
    return 0.


def target_at(index, anchor, clearance):
    if type(index)is not int or not 0 <= index <= 13000 or type(anchor)is not int:
        raise ValueError('Exact26s/500Hz index and native anchor required')
    code=anchor+round(displacement(index/500.,clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1,position=-12.5+(code+.5)*POSITION_BIN,velocity=0.,
                kp=(P_CODE+.5)*500/4095,kd=(D_CODE+.5)*5/4095,torque=0.)


def physical_bounds(axis, origin):
    if type(axis)is not int or axis not in (1,2,3) or not finite(origin):
        raise ValueError('Finite origin and known axis required')
    if axis in (1,3): return origin-LOCAL_TRAVEL,origin+LOCAL_TRAVEL
    return max(origin-LOCAL_TRAVEL,LOWER-.05),min(origin+LOCAL_TRAVEL,UPPER-UPPER_RESERVE)


def physical_sample(axis, position, origin, velocity):
    lo,hi=physical_bounds(axis,origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('Transport local spatial boundary exceeded')
    if not finite(velocity) or abs(velocity)>.5:
        raise ValueError('Transport speed exceeds .5rad/s')
    if axis==2 and min(position-LOWER,UPPER-position)<.03 and abs(velocity)>.20:
        raise ValueError('B speed inside30mrad of either face exceeds .20rad/s')


def position_bounds(axis,origin):
    lo,hi=physical_bounds(axis,origin)
    return (max(lo,LOWER+FREE_CLEARANCE),hi)if axis==2 else(lo,hi)


def check_sample(axis,position,origin,velocity):
    physical_sample(axis,position,origin,velocity)
    lo,hi=position_bounds(axis,origin)
    if not lo<=position<=hi:
        raise ValueError('Transport free-space reserve exceeded')


def entry(positions):
    if set(positions)!={1,2,3} or not all(finite(v)for v in positions.values()):
        raise ValueError('Three finite current positions required')
    clearance=positions[2]-LOWER;displacement(DURATION,clearance)
    bounds={a:position_bounds(a,p)for a,p in positions.items()}
    for a in (1,3):
        if not -12.5+POSITION_BIN<=bounds[a][0]<bounds[a][1]<=12.5-POSITION_BIN:
            raise ValueError('A/C native headroom unavailable')
    return dict(clearance=clearance,upper_clearance=UPPER-positions[2],duration=DURATION,
                spatial_bounds=bounds,commanded_C_extrema=[-REFERENCE_TRAVEL,0.],outward_hold=-REFERENCE_TRAVEL,
                nominal_command_speed_max=REFERENCE_SPEED,nominal_command_acceleration_max=1.5*REFERENCE_SPEED/RAMP_DURATION,local_penetration_limit=.05,
                active_free_clearance=.05,upper_free_reserve=.15,
                hardware_admission=False,free_motion_proven=False,
                target_excursion_is_not_actual_travel=True)
