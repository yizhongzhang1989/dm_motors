"""Pure pre-ENABLE evidence check for the physical903 supervision status.

Status version1 carries epoch, broker time, enabled/active/ready/latched flags,
start time, then accepted owner and monitor sequence/sent-time pairs.
The caller supplies its actual bounded publication trace and the independent
monitor's ARM receipt sequence. No node, socket, motor output or retry here.
"""

FRESH_NS = 20_000_000


def proof(status, now_ns, epoch, owner_trace, monitor_arm_sequence):
    if status is None:
        return None
    if len(status) != 12 or status[0] != 1 or status[1] != epoch:
        raise ValueError('Supervision version/epoch mismatch')
    if status[3] != 1 or status[4] != 0 or status[6] != 0 or status[7] != 0:
        raise ValueError('Supervision must be enabled, inactive and unlatched before ENABLE')
    if not (0 <= now_ns - status[2] < FRESH_NS):
        return None
    if status[5] != 1 or monitor_arm_sequence <= 0 or status[10] < monitor_arm_sequence:
        return None
    for sequence, sent_ns in ((status[8], status[9]), (status[10], status[11])):
        if not (sequence > 0 and 0 < sent_ns <= status[2]
                and 0 <= now_ns - sent_ns < FRESH_NS):
            return None
    if not any(row[0] == status[8] and row[1] == status[9] for row in owner_trace):
        raise ValueError('Accepted owner heartbeat is absent from actual publication trace')
    return dict(checked_ns=now_ns, status=list(status),
                independent_monitor_minimum_sequence=monitor_arm_sequence,
                owner_trace_joined=True, disabled_pre_enable_only=True)
