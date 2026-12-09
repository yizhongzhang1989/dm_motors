"""One fixed reverse-loading envelope; no extension of old translation admission."""
import math
from unloaded_native_envelope import loading_target_allowed, loading_wire_allowed

ANCHOR = 53911
P_CODE, D_CODE, PEAK = 328, 128, 61


def wire_allowed(codes, anchor):
    return (type(anchor) is int and anchor == ANCHOR and
            loading_wire_allowed(codes, anchor-419, P_CODE, D_CODE, PEAK))


def target_allowed(target, anchor):
    return (type(anchor) is int and anchor == ANCHOR and
            loading_target_allowed(target, anchor-419, P_CODE, D_CODE, PEAK))


def validate_plan(rows, baseline):
    """Exact reversal of the hash-bound old waveform, fixed anchor and gains."""
    if len(rows) != 13001 or len(baseline) != len(rows):
        raise ValueError('Complete fixed26-second grid required')
    for row, base in zip(rows, baseline):
        if row.keys() != base.keys() or any(row[k] != base[k] for k in row
                                           if k not in ('position','kp','kd','torque')):
            raise ValueError('Reverse plan changes an unselected field')
        base_code=int((float(base['position'])+12.5)*65535/25)
        code=ANCHOR-(base_code-53019)
        expected=dict(position=(code+.5)*25/65535-12.5,kp=(P_CODE+.5)*500/4095,
                      kd=(D_CODE+.5)*5/4095,torque=-float(base['torque']))
        if any(not math.isfinite(float(row[k])) or float(row[k]) != v for k,v in expected.items()):
            raise ValueError('Reverse waveform/anchor/gain mismatch')
        target=dict(mode=1,**{k:float(row[k]) for k in ('position','velocity','kp','kd','torque')})
        if not target_allowed(target,ANCHOR):
            raise ValueError('Reverse target outside selected native envelope')
    return dict(rows=len(rows),anchor=ANCHOR,P_code=P_CODE,D_code=D_CODE,peak_ff_codes=PEAK,
                direction=-1,position_min_code=ANCHOR-419,position_max_code=ANCHOR)
