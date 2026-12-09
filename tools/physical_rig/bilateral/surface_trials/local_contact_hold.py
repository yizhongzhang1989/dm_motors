"""Finite local negative-face loading, partial unloading and held-input release.

The three plateaus test hysteresis at a repeated command. They do not prove
physical contact or calibrated force. No hardware I/O or admission here.
"""
import math

POSITION_BIN = 25 / 65535
DURATION = 26.
PHASES = (0., 1., 5., 9., 13., 18., 21., 26.)
LOWER = -334.6834718193886
UPPER = -328.99126610741183
TRAVEL = .05
P_CODE, D_CODE = 82, 164
FIRST_PLATEAU, SECOND_PLATEAU = .025, .05


def finite(x):
    return type(x) in (int,float) and math.isfinite(x)


def smooth(x):
    x=min(1.,max(0.,x))
    return x*x*x*(10+x*(-15+6*x))


def displacement(t):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite local contact input')
    if t<=5.: return FIRST_PLATEAU*smooth((t-1.)/4.)
    if t<=9.: return FIRST_PLATEAU
    if t<=13.: return FIRST_PLATEAU+(SECOND_PLATEAU-FIRST_PLATEAU)*smooth((t-9.)/4.)
    if t<=18.: return SECOND_PLATEAU
    return SECOND_PLATEAU-(SECOND_PLATEAU-FIRST_PLATEAU)*smooth((t-18.)/3.)


def target_at(index,anchor):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite500Hz index required')
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native anchor required')
    code=anchor+round(displacement(index/500.)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('Native position range exceeded')
    return dict(mode=1,position=-12.5+(code+.5)*POSITION_BIN,velocity=0.,
                kp=(P_CODE+.5)*500/4095,kd=(D_CODE+.5)*5/4095,torque=0.)


def position_bounds(axis,origin):
    if type(axis) is not int or axis not in (1,2,3) or not finite(origin):
        raise ValueError('Valid axis and origin required')
    if axis in (1,3): return origin-TRAVEL,origin+TRAVEL
    return max(origin-TRAVEL,LOWER-.05),min(origin+TRAVEL,UPPER-.15)


def check_position(axis,position,origin):
    lo,hi=position_bounds(axis,origin)
    if not finite(position) or not lo<=position<=hi:
        raise ValueError(f'Local contact position boundary on axis {axis}: {position} outside [{lo}, {hi}]')


def entry(positions):
    if set(positions)!={1,2,3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current coordinates required')
    clearance=positions[2]-LOWER
    if not -.005 <= clearance <= .02:
        raise ValueError('Local contact requires near-face starting geometry')
    if not all(-12.5+TRAVEL<=positions[a]<=12.5-TRAVEL for a in (1,3)):
        raise ValueError('A/C native range headroom unavailable')
    for a,p in positions.items(): check_position(a,p,p)
    return dict(clearance=clearance,commanded_C_travel=SECOND_PLATEAU,
                spatial_bounds={a:position_bounds(a,p) for a,p in positions.items()},
                nominal_command_speed_max=1.875*(SECOND_PLATEAU-FIRST_PLATEAU)/3.,
                speed_limit=.5,native_effort_limit=.8,local_penetration_limit=.05,
                hardware_admission=False,contact_proven=False)
