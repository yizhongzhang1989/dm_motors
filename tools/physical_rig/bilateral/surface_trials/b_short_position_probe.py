"""Prospective short B position hold; never grants hardware admission.

Anchor is a fresh, independently checked native position code. The step is
79 position bins (30.137 mrad), held until the existing finite stop protocol.
Full P+D+FF guards and current-boundary model review are required separately.
"""
DURATION = 1.2
DRIVE_AFTER = .3
STEP_CODES = 79
KP_CODE = 164
KD_CODE = 819
TRANSIT = .045
MAX_TRAVEL = .06


def plan_rows(anchor_code, direction=1):
    if type(direction) is not int or direction != 1:
        raise ValueError('Only inward positive B positioning is defined')
    if type(anchor_code) is not int or not 1 <= anchor_code <= 65534-STEP_CODES:
        raise ValueError('Native position anchor and step must remain inside mapping')
    rows = []
    for t, delta, ff in [(0., 0, None), (.002, 0, 2050), (.3, STEP_CODES, 2050),
                         (.4, STEP_CODES, 2050), (DURATION, STEP_CODES, None)]:
        rows.append(dict(time=t, axis=2, position=(anchor_code+delta+.5)*25/65535-12.5,
                         velocity=0., kp=(KP_CODE+.5)*500/4095,
                         kd=(KD_CODE+.5)*5/4095,
                         torque=0. if ff is None else (ff+.5)*20/4095-10))
    return rows
