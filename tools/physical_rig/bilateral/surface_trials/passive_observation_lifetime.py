"""Separate the two-second measurement from its finite read-session lifetime.

The deployed driver stops starting reads with 20 ms left in the session.
Its 8 ms cadence and the existing 20 ms request-observation clock allowance
need 48 ms beyond the measurement. A 50 ms reserve preserves the original
measurement freshness requirement and remains below the 2.1 s session cap.
"""
import math

READ_RESERVE = .050
MAXIMUM_SESSION = 2.1


def session_duration(measurement_duration):
    if (type(measurement_duration) not in (int, float) or
            not math.isfinite(measurement_duration) or measurement_duration <= 0):
        raise ValueError('Finite positive measurement duration required')
    result = measurement_duration + READ_RESERVE
    if result > MAXIMUM_SESSION:
        raise ValueError('Measurement exceeds finite observation session')
    return result
