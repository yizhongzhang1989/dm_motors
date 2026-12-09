"""Finite position-based calibration proposal; no I/O or hardware admission."""
import math
from ac_bidirectional_identification_profile import anchor_from_native
RATE, END = 500, 13000
A_ANCHOR, C_ANCHOR = 47057, 55626
NAME = 'AC_bidirectional_AdampedP0D491_CpositionP328D128_Q86_v1'
def delta(index):
    if type(index) is not int or not 0 <= index <= END:
        raise ValueError('Finite 500Hz grid required')
    if index > 12100: return -delta(24200-index)
    if index < 11500 or index > 12700: value=0.
    elif index <= 11800: value=86*.5*(1-math.cos(math.pi*(index-11500)/300.))
    elif index <= 12400: value=86*math.cos(math.pi*(index-11800)/600.)
    else: value=-86*.5*(1+math.cos(math.pi*(index-12400)/300.))
    return math.floor(value+.5) if value >= 0 else -math.floor(-value+.5)
def codes_at(axis,index,anchor=A_ANCHOR):
    d=delta(index)
    if anchor != A_ANCHOR or axis not in (1,3):
        raise ValueError('Only selected native253 A/C anchors')
    return (32767,2047,0,491,2047 if index==0 else 2049) if axis==1 else (C_ANCHOR+d,2047,328,128,2047)
def target_at(axis,index,anchor=A_ANCHOR):
    p,v,k,d,f=codes_at(axis,index,anchor)
    return dict(mode=1,position=(p+.5)*(25./65535.)-12.5 if axis==1 else (p+.5)*25./65535.-12.5,
                velocity=0.,kp=0. if k==0 else (k+.5)*500./4095.,kd=(d+.5)*5./4095.,
                torque=0. if axis==3 or index==0 else (f+.5)*(20./4095.)-10.)
def metadata(anchor=A_ANCHOR):
    codes_at(1,0,anchor)
    return dict(name=NAME,A_anchor=anchor,C_anchor=C_ANCHOR,rate=RATE,last_index=END,duration=26.,
                A_P_code=0,A_D_code=491,A_FF_code=2049,C_P_code=328,C_D_code=128,
                C_position_delta_codes=86,C_position_delta_rad=86*25./65535.,C_FF_code=2047,
                initial_requested_torque=0.,final_rest_s=.6,B='off throughout; no commands',hardware_admission=False)
