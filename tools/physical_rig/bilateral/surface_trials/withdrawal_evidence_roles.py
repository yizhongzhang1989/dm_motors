"""Evidence deadlines by observer role; the raw actuation deadline stays 4 ms."""

RAW_ZERO_DEADLINE = .004
MONITOR_ROLE = 'independent_monitor'
PARENT_ROLE = 'coordinator_parent'


def evidence_deadline(role):
    if role == MONITOR_ROLE:
        return .004
    if role == PARENT_ROLE:
        return .020
    raise ValueError('Explicit independent_monitor or coordinator_parent role required')


def validate_evidence_deadline(value):
    if type(value) is not float or value not in (.004, .020):
        raise ValueError('Evidence deadline must be the bound monitor4ms or parent20ms')
    return value
