"""Prospective 26 s unloaded position input; model preparation only.

Integer position offsets use the existing half-away-from-zero convention.
The final segment is moving when the separate finite producer withdraws.
This module sends no commands and does not authorize hardware execution.
"""

POSITION_BIN = 25.0 / 65535
INDICES = (0, 500, 2500, 6500, 10500, 11500, 13000)
OFFSETS = (0, 0, 210, -210, 210, 210, 367)
P_CODE = 246
D_CODE = 328
KNOT_COUNT = 13001

# Trim acceleration/reversal take-up before measuring sustained progress.
# Each tuple contains analysis start/end, complete segment start/end and codes.
MOTION_WINDOWS = (
    (1.5, 4.5, 1.0, 5.0, 0, 210),
    (5.5, 12.5, 5.0, 13.0, 210, -210),
    (13.5, 20.5, 13.0, 21.0, -210, 210),
    (23.5, 25.9, 23.0, 26.0, 210, 367),
)


def offset_code(index):
    if type(index) is not int or not 0 <= index < KNOT_COUNT:
        raise ValueError('One integer sample in the fixed 26 s plan required')
    for j in range(1, len(INDICES)):
        if index <= INDICES[j]:
            denominator = INDICES[j] - INDICES[j - 1]
            numerator = (OFFSETS[j - 1] * denominator
                         + (OFFSETS[j] - OFFSETS[j - 1])
                         * (index - INDICES[j - 1]))
            return ((numerator + denominator // 2) // denominator
                    if numerator >= 0 else
                    -((-numerator + denominator // 2) // denominator))
    raise AssertionError('Missing fixed input segment')


def rows(anchor):
    if type(anchor) is not int or not 0 <= anchor - 210 <= anchor + 367 <= 65535:
        raise ValueError('Anchor must contain the complete native stroke')
    return [dict(time=i / 500.0, axis=3,
                 position=(anchor + offset_code(i) + .5) * 25 / 65535 - 12.5,
                 velocity=0.0, kp=(P_CODE + .5) * 500 / 4095,
                 kd=(D_CODE + .5) * 5 / 4095, torque=0.0)
            for i in range(KNOT_COUNT)]
