"""Prospective AB loading input bound to native185; no hardware admission.

This passive envelope admits only the two selected native gain tuples. The
immutable timed plan, source identity, raw joins and full effort guards remain
separate requirements; envelope membership alone does not prove execution.
"""
import math

ANCHOR=53632
REST_P,REST_D,RAMP_D,PEAK=328,128,205,120
RAMP_INDEX,RAMP_ROWS=12500,500


def selected(index):
    if type(index) is not int or not 0<=index<=13000:
        raise ValueError('Selected 500Hz knot required')
    ramp=index>=RAMP_INDEX
    if index<12500:delta=0
    elif index<12700:delta=math.floor(49.*(index-12500)/200.+.5)
    elif index<12775:delta=49
    elif index>=12925:delta=120
    else:delta=49+math.floor(71.*(index-12775)/150.+.5)
    return (ANCHOR,2047,0 if ramp else REST_P,RAMP_D if ramp else REST_D,2047+delta)


def target_at(index):
    p,v,k,d,t=selected(index)
    return dict(mode=1,position=(p+.5)*25/65535-12.5,velocity=0.,
                kp=0. if k==0 else (k+.5)*500/4095,kd=(d+.5)*5/4095,
                torque=(t-2047)*(20/4095))


def wire_allowed(codes,anchor):
    if (type(anchor) is not int or anchor!=ANCHOR or len(codes)!=5 or
            any(type(v) is not int for v in codes) or tuple(codes[:2])!=(ANCHOR,2047)):
        return False
    return (tuple(codes[2:])==(REST_P,REST_D,2047) or
            tuple(codes[2:4])==(0,RAMP_D) and 2047<=codes[4]<=2047+PEAK)


def target_allowed(target,anchor):
    try:
        keys=('position','velocity','kp','kd','torque')
        if (type(target['mode']) is not int or target['mode']!=1 or
                any(type(target[k])not in (int,float) or not math.isfinite(target[k])for k in keys)):
            return False
        if target['position']!=(ANCHOR+.5)*25/65535-12.5 or target['velocity']!=0.:
            return False
        k=0 if target['kp']==0. else REST_P
        d=RAMP_D if k==0 else REST_D
        if target['kp']!=(0. if k==0 else (k+.5)*500/4095) or target['kd']!=(d+.5)*5/4095:
            return False
        t=int((target['torque']+10)*4095/20)
        return wire_allowed((ANCHOR,2047,k,d,t),anchor) and target['torque']==(t-2047)*(20/4095)
    except (KeyError,TypeError,ValueError,OverflowError):
        return False


def validate_plan(rows,baseline):
    if len(rows)!=13001 or len(baseline)!=len(rows):
        raise ValueError('Complete fixed26-second grid required')
    for i,(row,base) in enumerate(zip(rows,baseline)):
        if row.keys()!=base.keys() or any(row[k]!=base[k]for k in row if k not in ('position','kp','kd','torque')):
            raise ValueError('Torque plan changes an unselected field')
        if float(row['time'])!=i/500:
            raise ValueError('Exact 500Hz grid required')
        expected=target_at(i)
        if any(float(row[k])!=expected[k]for k in ('position','velocity','kp','kd','torque')):
            raise ValueError('Selected hold/ramp waveform mismatch')
        if not target_allowed(expected,ANCHOR):
            raise ValueError('Selected target outside two-mode envelope')
    return dict(rows=13001,anchor=ANCHOR,rest_P=REST_P,rest_D=REST_D,ramp_P=0,ramp_D=RAMP_D,
                peak_ff_codes=PEAK,ramp_index=RAMP_INDEX,ramp_rows=RAMP_ROWS,takeup_code=49,takeup_end_index=12700,final_ramp_index=12775,peak_hold_index=12925,direction=1)
