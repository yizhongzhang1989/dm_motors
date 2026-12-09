"""Polling cadence for the automatic experiment trigger, never a safety guard."""
ACTIVE_SECONDS = .020
PREACTIVE_SECONDS = .100


def interval(result):
    # The original evaluator supplies these reasons when an axis is disabled,
    # has no active target, or does not belong to the selected active source.
    # Motor supervision and public cancellation run independently of this poll.
    if isinstance(result, dict):
        reasons = result.get('reasons')
        if isinstance(reasons, list) and any(
                reason in ('1:not-selected-active', '2:not-selected-active',
                           '3:not-selected-active') for reason in reasons):
            return PREACTIVE_SECONDS
    return ACTIVE_SECONDS
