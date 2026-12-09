"""Fixed signed MIT force ramps and unloads; pure preparation, never hardware I/O.

C uses native P=0,D=5. A keeps its existing P=0,D=3 profile. Native FF
compensates the encoded zero-velocity bias, then adds the declared force.
The decoded D+FF envelope is conditional on native internal velocity within
+/-0.1rad/s. Delayed raw reports do not establish that internal bound.
No claim is made about calibrated physical torque or passive hardware behavior.
"""
from fractions import Fraction
import math
from native_a_damping_proof import decode,require

PERIOD=.01
TTL=.03
SOURCE_DEADLINE=.02
HOLD_SECONDS=.94
STOP_DEADLINE=.96
KD_CODE=4095
BASE_FF=2060
PEAK_CODES=60
TSTEP=20/4095
OFFSETS=tuple([0]*3+[-6*i for i in range(1,11)]+[-60]*10+
              [-48,-36,-24,-12,0]+[0]*20+
              [6*i for i in range(1,11)]+[60]*10+
              [48,36,24,12,0]+[0]*20)
COUNT=len(OFFSETS)
WITHDRAWAL_SEQUENCES=(24,69)
REQUIRED_EDGES=tuple([1]+[i+1 for i in range(1,COUNT)if OFFSETS[i]!=OFFSETS[i-1]]+[COUNT])

def offset(sequence):
    require(type(sequence)is int and 1<=sequence<=COUNT,'Force source sequence outside fixed plan')
    return OFFSETS[sequence-1]

def target(sequence):
    # C has no FF residual compensation. Request the interval center to make
    # floor encoding independent of tiny inverse-codec rounding differences.
    ff=BASE_FF+offset(sequence)
    return dict(mode=1,position=0.,velocity=0.,kp=0.,kd=5.,
                torque=(ff+.5)*20/4095-10,velocity_limit=0.,current_ratio=0.)

def codes(sequence):return (32767,2047,0,KD_CODE,BASE_FF+offset(sequence))

def wire(sequence):
    p,v,k,d,t=codes(sequence)
    return bytes((p>>8,p&255,v>>4,((v&15)<<4)|(k>>8),k&255,d>>4,((d&15)<<4)|(t>>8),t&255))

def native_effort(sequence,velocity):
    require(math.isfinite(velocity),'Nonfinite velocity')
    _,v,k,d,t=codes(sequence)
    return (d*5/4095)*(-50+v*100/4095-velocity)+(-10+t*20/4095)

def exact_effort(sequence,velocity):
    _,v,k,d,t=codes(sequence)
    return Fraction(d*5,4095)*(Fraction(v*100,4095)-50-velocity)+Fraction(t*20,4095)-10

def definition(start,source):
    require(math.isfinite(start)and isinstance(source,str)and source,'Invalid force plan identity/time')
    return dict(start=start,source=source,offset_codes=list(OFFSETS),period=PERIOD,
                hold_seconds=HOLD_SECONDS,stop_deadline=STOP_DEADLINE)

def validate_definition(d,source):
    require(d==definition(d['start'],source),'Force definition changed')

def summary():
    bound=max(abs(exact_effort(s,v))for s in range(1,COUNT+1)for v in (Fraction(-1,10),Fraction(1,10)))
    return dict(count=COUNT,offset_codes=list(OFFSETS),period_s=PERIOD,TTL_s=TTL,
                native_damping=5,baseline_FF_code=BASE_FF,peak_nominal_force_Nm=PEAK_CODES*TSTEP,
                full_native_effort_bound_Nm=float(bound),velocity_domain_rad_s=[-.1,.1],
                velocity_domain_signal='native_internal_velocity_not_delayed_report',
                withdrawal_sequences=list(WITHDRAWAL_SEQUENCES),hold_seconds=HOLD_SECONDS,
                stop_deadline=STOP_DEADLINE,physical_calibration_proven=False,
                actual_moving_withdrawal_proven=False,hardware_admission=False)
