"""Require the existing feedback limits before leaving disabled discovery."""


def initial_feedback_ready(latest, state_times, now):
    if set(latest) != {1, 2, 3} or set(state_times) != {1, 2, 3}:
        return False
    return all(0 <= now-r['ns'] < 20000000 and r['at'] <= now and
               0 <= r['at']-r['ns'] < 8000000 and
               0 <= now-state_times[i] < 20000000
               for i, r in latest.items())
