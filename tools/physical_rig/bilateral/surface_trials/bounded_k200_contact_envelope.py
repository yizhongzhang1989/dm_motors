"""Finite C request envelope for the exact bounded K200 contact profile.

This is the independent request/wire envelope, not a replacement for the
source's fresh-feedback guard. All position codes remain within the original
declared path extrema. Exact time/gain/projection correspondence is also
verified from the source history and raw frames in the capture audit.
"""
import csv
import math
from unloaded_runtime_context import profile, checked, COMPLETE_K200_BOUNDED_ID
from bounded_k200_contact26 import target_at as make_target

_profile = profile()
if _profile['profile_id'] != COMPLETE_K200_BOUNDED_ID:
    raise ValueError('Bounded envelope requires its exact source profile')
ANCHOR, DISTANCE = _profile['anchor'], _profile['clearance']
PLAN_SHA = _profile['plan']['sha256']
C_RELEASE_DIRECTION = 1
_keys = ('position','velocity','kp','kd','torque')
_rows = list(csv.DictReader(checked(_profile['plan']).decode().splitlines()))
_targets = tuple(tuple(float(r[k]) for k in _keys) for r in _rows)


def encode(v):
    return (int((v[0]+12.5)*65535/25), int((v[1]+50)*4095/100),
            int(v[2]*4095/500), int(v[3]*4095/5), int((v[4]+10)*4095/20))


if (len(_rows) != 13001 or any(float(r['time']) != i/500. or r['axis'] != '3'
        or v != tuple(make_target(i, ANCHOR, DISTANCE)[k] for k in _keys)
        for i,(r,v) in enumerate(zip(_rows,_targets)))):
    raise ValueError('Exact bounded position path and gain schedule required')
_wire = tuple(encode(v) for v in _targets)
POSITION_CODES = (min(v[0] for v in _wire), max(v[0] for v in _wire))
GAIN_CODES = frozenset(v[2] for v in _wire)


def proposed_target(i, anchor):
    return make_target(i, anchor, DISTANCE)


def selected(index):
    return _wire[index]


def target_at(index):
    return dict(mode=1, **dict(zip(_keys, _targets[index])))


def wire_allowed(codes, anchor):
    return (type(anchor) is int and anchor == ANCHOR
            and isinstance(codes,(list,tuple)) and len(codes)==5
            and all(type(v) is int for v in codes)
            and POSITION_CODES[0] <= codes[0] <= POSITION_CODES[1]
            and codes[1]==2047 and codes[2] in GAIN_CODES and tuple(codes[3:])==(1638,2047))


def target_allowed(target, anchor):
    try:
        if (type(target['mode']) is not int or target['mode'] != 1
                or not all(type(target[k]) in (int,float) and math.isfinite(target[k]) for k in _keys)):
            return False
        values=tuple(target[k] for k in _keys);codes=encode(values)
        return (wire_allowed(codes,anchor) and values[1]==values[4]==0.
                and values[2]==(codes[2]+.5)*500/4095 and values[3]==1638.5*5/4095
                and abs(values[0]-(-12.5+(codes[0]+.5)*25/65535))<=1e-10)
    except (KeyError,TypeError,ValueError,OverflowError):
        return False


def validate_plan(rows, baseline=None):
    if baseline is not None and baseline != ANCHOR:
        raise ValueError('Static baseline differs')
    if (len(rows)!=13001 or any(float(r['time'])!=i/500. or float(r['axis'])!=3
            or tuple(float(r[k]) for k in _keys)!=_targets[i] for i,r in enumerate(rows))):
        raise ValueError('Exact plan differs')
    return dict(rows=13001,anchor=ANCHOR,P_codes=sorted(GAIN_CODES),D_codes=[1638],
                FF_codes=[2047],position_codes=list(POSITION_CODES),hardware_admission=False)
