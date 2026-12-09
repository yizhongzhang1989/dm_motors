"""Reject an initial observation session that cannot cover the full startup.

Called by each actual passive supervisor before binding the one scheduled GO.
The existing driver cap, 50ms read reserve and no-renewal rule are unchanged.
There is no I/O, clock extension, retry or synthetic observation here.
"""
import math
from free_burden_start_reverse26 import BURDEN_WINDOWS, PASSIVE_OBSERVATION_WINDOWS
from passive_observation_lifetime import session_duration


def next_session_duration(windows):
    index = len(windows)
    if not 0 <= index < len(PASSIVE_OBSERVATION_WINDOWS):
        raise ValueError('No undeclared passive observation session')
    begin, end = PASSIVE_OBSERVATION_WINDOWS[index]
    return session_duration(end-begin)


def verify_initial_coverage(windows, planned_go):
    if len(windows) != 1 or not math.isfinite(planned_go):
        raise ValueError('One actual initial observation and finite scheduled GO required')
    first = windows[0]
    duration = PASSIVE_OBSERVATION_WINDOWS[0][1]
    end = BURDEN_WINDOWS[0][2]
    requested = first['requested']
    if (type(requested) not in (int, float) or not math.isfinite(requested)
            or first['duration'] != duration
            or abs(first['session_duration']-(duration+.05)) > 1e-12
            or first['session_duration'] > 2.1
            or first['reply'] is None or first['last'] is None
            or not 0 <= planned_go-requested <= duration-end+1e-9):
        raise ValueError('Initial finite read session cannot cover complete startup')
    return dict(planned_go=planned_go, observation_requested=requested,
                measurement_end=requested+duration, startup_end=planned_go+end,
                maximum_start_lead=duration-end, read_reserve=.05)
