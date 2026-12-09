"""Bounded FIFO service for typed feedback during the existing ABC off tail.

The caller retains the original raw-frame validation, OffProof.tail checks and
heartbeat. This helper cannot erase a failure or rescue an expired matched
sample. It never runs during active control or after a sealed disabled tail.
"""

TRIGGER_S = .012
FRESH_S = .020
WORK_S = .002
MAX_MESSAGES = 96


def service_disabled_feedback(off, take, receive, clock):
    """Take at most one message per axis per round; preserve each axis's FIFO."""
    now = clock()
    if off.fence is None or off.sealed_at is not None or off.failure is not None:
        return 0
    axes = tuple(off.axes)

    def pending(at):
        ages = []
        missing = False
        for axis in axes:
            matched = off.axes[axis]['latest_matched']
            if matched is None:
                missing = True
            else:
                age = at - matched['receive_time']
                if not 0 <= age < FRESH_S:
                    return False
                ages.append(age)
        return missing or any(age >= TRIGGER_S for age in ages)

    if not pending(now):
        return 0
    count = 0
    while count < MAX_MESSAGES and clock() - now < WORK_S and pending(clock()):
        progress = False
        for axis in axes:
            if count >= MAX_MESSAGES or clock() - now >= WORK_S or off.failure is not None:
                return count
            message = take(axis)
            if message is None:
                continue
            receive(axis, message)
            count += 1
            progress = True
        if not progress:
            break
    return count
