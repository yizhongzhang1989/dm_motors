"""Pure TX-phase proof for the fixed positive P0/D819 rising input.

This checks the decoded complete native tuple. The caller must additionally
bind the actual source, enabled state, feedback timestamp and wire freshness.
"""
import math

DURATION = 1.2
MAX_LAG = .020
MAX_LEAD = .002
KNOTS = (0., .002, *[x / 1000 for x in range(300, 601, 30)], DURATION)
CODES = (2047, 2050, *range(2081, 2092), 2047)


def phase_supported(actual, elapsed, drive_only=False):
    if (type(elapsed) not in (int, float) or not math.isfinite(elapsed)
            or elapsed < 0 or elapsed >= DURATION
            or type(drive_only) is not bool
            or not isinstance(actual, (list, tuple)) or len(actual) != 5
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in actual)):
        return False
    fixed = (32767 * 25 / 65535 - 12.5, 2047 * 100 / 4095 - 50, 0., 1.)
    if any(abs(a-b) > 1e-10 for a, b in zip(actual[:4], fixed)):
        return False
    for i, code in enumerate(CODES[:-1]):
        if drive_only and not 2081 <= code <= 2091:
            continue
        if (KNOTS[i] - MAX_LEAD <= elapsed < KNOTS[i+1] + MAX_LAG
                and abs(actual[4] - (code * 20 / 4095 - 10)) <= 1e-10):
            return True
    return False
