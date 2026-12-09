"""One finite passive-A entry read for preparation, with no burden score.

The original measurement keeps its 1.9-second startup window. This separate
task needs the read through GO+150 ms and may finish as early as GO+1.5 s.
The original 150 ms maximum start lead and 50 ms read reserve are retained.
Independent raw compact feedback covers the subsequent whole arrival window.
"""
import math
from passive_observation_lifetime import session_duration

WINDOWS = ((0., .3),)
MAXIMUM_START_LEAD = .15
AFTER_START_COVERAGE = .15


def next_session_duration(windows):
    if windows:
        raise ValueError('One finite pose entry observation only')
    return session_duration(WINDOWS[0][1])


def verify_initial_coverage(windows, planned_go):
    if len(windows) != 1 or not math.isfinite(planned_go):
        raise ValueError('One finite original pose entry observation required')
    first = windows[0]
    requested = first['requested']
    duration = WINDOWS[0][1]
    if (type(requested) not in (int, float) or not math.isfinite(requested)
            or first['duration'] != duration
            or first['session_duration'] != session_duration(duration)
            or first['reply'] is None or first['last'] is None
            or not 0 <= planned_go-requested <= MAXIMUM_START_LEAD+1e-9):
        raise ValueError('Initial pose observation cannot cover original start fence')
    return dict(planned_go=planned_go, observation_requested=requested,
                observation_end=requested+duration,
                required_startup_end=planned_go+AFTER_START_COVERAGE,
                maximum_start_lead=MAXIMUM_START_LEAD, read_reserve=.05,
                measurement_credit=False)
