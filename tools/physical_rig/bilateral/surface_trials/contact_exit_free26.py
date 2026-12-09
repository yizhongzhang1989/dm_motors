"""Near-contact exit with a moving command at fixed26s withdrawal.

Command travel is not authorization for actual travel. The existing local
position, speed and penetration guards remain mandatory in both supervisors.
"""
from contact_k200_load26 import (LOWER, UPPER, POSITION_BIN, finite, smooth,
    position_bounds, check_sample, TRAVEL, LOCAL_TRAVEL, ENTRY_ARITHMETIC_EPSILON)

DURATION = 26.
PHASES = (0., 1., 15., 24., 25., 26.)
P_CODE, D_CODE = 82, 164


def displacement(t, clearance):
    if (not finite(t) or not 0 <= t <= DURATION or not finite(clearance)
            or not -ENTRY_ARITHMETIC_EPSILON <= clearance <= .006+ENTRY_ARITHMETIC_EPSILON):
        raise ValueError('Finite26s input and measured0..6mrad clearance required')
    if t <= 15.:
        return -.100*smooth((t-1.)/14.)
    if t <= 24.:
        return -.100
    if t <= 25.:
        x=t-24.
        return -.100-.020*(2.5*x**4-3*x**5+x**6)
    return -.110-.020*(t-25.)


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000 or type(anchor) is not int:
        raise ValueError('Exact26s/500Hz index and native anchor required')
    code=anchor+round(displacement(index/500.,clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1,position=-12.5+(code+.5)*POSITION_BIN,velocity=0.,
        kp=(P_CODE+.5)*500/4095,kd=(D_CODE+.5)*5/4095,torque=0.)


def entry(positions):
    if set(positions)!={1,2,3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current positions required')
    clearance=positions[2]-LOWER
    displacement(DURATION,clearance)
    bounds={a:position_bounds(a,p) for a,p in positions.items()}
    for a in (1,3):
        if not -12.5+POSITION_BIN <= bounds[a][0] < bounds[a][1] <= 12.5-POSITION_BIN:
            raise ValueError('A/C native headroom unavailable')
    return dict(clearance=clearance,duration=DURATION,spatial_bounds=bounds,
        commanded_C_extrema=[-.130,0.],outward_hold=-.100,
        nominal_command_speed_max=.020,local_penetration_limit=.05,
        hardware_admission=False,contact_proven=False,free_motion_proven=False,
        target_excursion_is_not_actual_travel=True)
