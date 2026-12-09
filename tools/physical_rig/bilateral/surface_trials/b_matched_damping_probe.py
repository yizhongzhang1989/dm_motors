"""One prospective offline B probe; current geometry and hardware approval absent.

Native Kd code491 reduces damping while FF code2080 preserves the former
Kd819/FF2081 zero-speed net input to within six micro-newton-metres.
"""

DURATION = 1.2
DRIVE_AFTER = .5
TRANSIT = .03
MAX_TRAVEL = .20
KD_CODE = 491
NEUTRAL_FF_CODE = 2049
DRIVE_FF_CODE = 2080


def plan_rows():
    codes = (None, NEUTRAL_FF_CODE, DRIVE_FF_CODE, DRIVE_FF_CODE, None)
    return [dict(time=t, axis=2, position=0., velocity=0., kp=0.,
                 kd=(KD_CODE + .5) * 5 / 4095,
                 torque=0. if code is None else (code + .5) * 20 / 4095 - 10)
            for t, code in zip((0., .002, .3, .4, DURATION), codes)]
