"""Finite current-limit withdrawal; no ROS, device writes, or zero-limit target.

This is an experimental source plan, not a physical release qualification.
The driver must already own a live mode4 activation. After this plan ends,
the source stops publishing and the driver's short streaming TTL requests FD.
"""
import math
import struct

PERIOD=.01
RAMP_DURATION=.30
FINAL_HOLD=.05
STREAM_TTL=.03
INITIAL_CODE=600
FINAL_CODE=1
VELOCITY_CODE=2
MOVING_START=.8
MOVING_BLEND=.1
MOVING_V0=.005
MOVING_V1=.003
MOVING_PROJECTION_V=.006
MOVING_DISPATCH_LOOKAHEAD=.006


def moving_increment(elapsed):
    """Position integral of a smooth5-to3mrad/s velocity transition."""
    if not math.isfinite(elapsed)or not 0<=elapsed<=.4:raise ValueError('Invalid moving release time')
    t=min(elapsed,MOVING_BLEND);u=t/MOVING_BLEND
    return (MOVING_V0*t+(MOVING_V1-MOVING_V0)*MOVING_BLEND*(u**3-.5*u**4)
            +MOVING_V1*max(0.,elapsed-MOVING_BLEND))


def moving_position(definition,sequence):
    if type(sequence)is not int or not 1<=sequence<=35:raise ValueError('Invalid moving release sequence')
    start=definition['reference_position']+MOVING_PROJECTION_V*(definition['start']-definition['reference_ns']*1e-9+MOVING_DISPATCH_LOOKAHEAD)
    return start+moving_increment((sequence-1)*PERIOD)


def sample(elapsed,endpoint_dwell=0.):
    if endpoint_dwell not in(0.,.1):raise ValueError('Unsupported endpoint dwell')
    if not math.isfinite(elapsed)or elapsed<0:raise ValueError('Invalid release time')
    if elapsed>=endpoint_dwell+RAMP_DURATION+FINAL_HOLD-1e-12:return None
    elapsed=max(0.,elapsed-endpoint_dwell)
    step=min(30,int((elapsed+1e-12)/PERIOD))
    return max(FINAL_CODE,INITIAL_CODE-((INITIAL_CODE-FINAL_CODE)*step)//30)


def current_ratio(code):
    if type(code)is not int or not FINAL_CODE<=code<=INITIAL_CODE:raise ValueError('Invalid nonzero current code')
    # Center within the protocol bin: binary float roundoff must never encode0.
    # The first target must retain the existing6% cap; adding a bin offset
    # there would exceed the deployed driver's safety limit.
    ratio=min(.06,(code+.25)/10000)
    assert math.floor(ratio*10000)==code
    return ratio


def verify_targets(targets,expected_position,require_final=True):
    """Verify mode4 data from fixed-endpoint handover through withdrawal."""
    expected=struct.unpack('<f',struct.pack('<f',expected_position))[0]
    previous=INITIAL_CODE;codes=[]
    for data in targets:
        if len(data)!=8:raise ValueError('Malformed target')
        q,v,i=struct.unpack('<fHH',bytes(data))
        if q!=expected or v!=VELOCITY_CODE or not FINAL_CODE<=i<=previous:
            raise ValueError('Target position, velocity or decreasing current envelope violated')
        previous=i;codes.append(i)
    if not codes or codes[0]!=INITIAL_CODE:raise ValueError('Unchanged initial current limit missing')
    if require_final and codes[-1]!=FINAL_CODE:raise ValueError('Final nonzero limit missing')
    return codes
