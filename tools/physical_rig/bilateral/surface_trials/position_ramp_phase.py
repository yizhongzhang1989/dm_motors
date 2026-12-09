"""Finite TX-phase proof for the short P82/D491 B positioning ramp.

Retain the prior scout audit's 20ms delivery / 2ms early-boundary envelope.
This verifies a decoded native command against its TX time; the caller must
also bind source, GO, raw chronology and same-packet feedback freshness.
"""
import math

POSITION_BIN = 25/65535
MAX_LAG = .020
MAX_LEAD = .002


def delta_at(elapsed):
    tick = math.floor(elapsed*500+1e-10)
    i = max(0, min(200, tick-150))
    return math.floor(79*i/200+.5)


def phase_supported(command, elapsed, anchor):
    if (type(anchor) is not int or not 1 <= anchor <= 65455 or len(command) != 5
            or type(elapsed) not in (int, float) or not math.isfinite(elapsed)
            or not 0 <= elapsed < 1.6):
        return False
    if any(type(x) not in (int, float) or not math.isfinite(x) for x in command):
        return False
    p, v, kp, kd, ff = command
    if any(abs(a-b)>1e-10 for a,b in zip((v,kp,kd),
            (2047*100/4095-50,82*500/4095,491*5/4095))):
        return False
    position_code = round((p+12.5)*65535/25)
    if abs(p-(position_code*25/65535-12.5))>1e-10:
        return False
    lo, hi = max(0.,elapsed-MAX_LAG), min(1.6,elapsed+MAX_LEAD)
    if not anchor+delta_at(lo) <= position_code <= anchor+delta_at(hi):
        return False
    # ARM's zero request can persist only through the original delivery bound.
    allowed_ff = ([2047] if lo < .002 else []) + ([2049] if hi >= .002 else [])
    return any(abs(ff-(code*20/4095-10))<1e-10 for code in allowed_ff)
