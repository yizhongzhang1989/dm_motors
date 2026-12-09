"""Necessary launch budget check, not a reservation or hardware admission.

Count the whole user's existing realtime workload, including unrelated audio.
Reserve the maximum planned source receivers, not only those seen last time.
The caller supplies a fresh census and a verified daemon limit. RealtimeKit
may also retain accounting or deny requests for other reasons: actual policy
requests and live thread validation remain mandatory before enable.
"""


def evaluate(*, existing_tids, planned_roles, thread_limit, reserve=2):
    if type(thread_limit) is not int or thread_limit <= 0:
        raise ValueError("Positive verified thread limit required")
    if type(reserve) is not int or reserve < 0:
        raise ValueError("Nonnegative reserve required")
    if (not isinstance(existing_tids, (list, tuple)) or
            any(type(tid) is not int or tid <= 0 for tid in existing_tids) or
            len(set(existing_tids)) != len(existing_tids)):
        raise ValueError("Unique positive live thread identities required")
    if (not isinstance(planned_roles, dict) or not planned_roles or
            any(not isinstance(role, str) or not role or
                type(count) is not int or count < 0
                for role, count in planned_roles.items())):
        raise ValueError("Named maximum concurrent role counts required")
    demanded = len(existing_tids) + sum(planned_roles.values()) + reserve
    return dict(budget_fits=demanded <= thread_limit,
                existing_threads=len(existing_tids),
                planned_roles=dict(planned_roles), reserve=reserve,
                total_with_reserve=demanded, thread_limit=thread_limit,
                headroom=thread_limit-demanded,
                realtime_requests_guaranteed=False,
                hardware_admission=False)
