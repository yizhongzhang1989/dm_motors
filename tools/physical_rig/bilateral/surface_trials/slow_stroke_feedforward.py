"""Finite offline C loading feedforward for the phase140 slow position plan.

This changes the loading apparatus input, not A/B friction compensation.
Only the two fixed hypotheses and their zero-input control are accepted.
The separate original finite producer still owns first-zero and disabling.
"""

INDICES = (0, 500, 2500, 2750, 6500, 6750, 13000)
SIGNS = (0, 1, 1, -1, -1, 1, 1)


def offset_code(index, amplitude):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Integer index in the fixed 26 s plan required')
    if type(amplitude) is not int or amplitude not in (0, 31, 61):
        raise ValueError('Only zero,31,61-code fixed comparisons are supported')
    for j in range(1, len(INDICES)):
        if index <= INDICES[j]:
            d = INDICES[j] - INDICES[j - 1]
            n = amplitude * (SIGNS[j - 1] * d
                             + (SIGNS[j] - SIGNS[j - 1])
                             * (index - INDICES[j - 1]))
            return ((n + d // 2) // d if n >= 0
                    else -((-n + d // 2) // d))
    raise AssertionError('Missing finite input interval')


def request(index, amplitude):
    return offset_code(index, amplitude) * 20.0 / 4095
