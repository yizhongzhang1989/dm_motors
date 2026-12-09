"""Prioritize acquisition through the deadline owned by the bound proof.

This controls polling and optional pacing, not acceptance of a zero command.
The proof independently checks the actuation and observation deadlines.
"""
import math


def _limit(proof):
    limit = proof.evidence_deadline
    if type(limit) is not float or not math.isfinite(limit) or not 0 < limit <= .020:
        raise ValueError('A finite bound proof evidence deadline is required')
    return limit


def pending(proof, now):
    if proof is None or proof.failure is not None or proof.withdrawal_confirmed is not None:
        return False
    binding = proof.binding
    event = None if binding is None else binding.event_time
    if event is None:
        if proof.plan_started is None:
            return False
        event = proof.plan_end
    limit = _limit(proof)
    return (type(now) in (int, float) and type(event) in (int, float)
            and math.isfinite(now) and math.isfinite(event)
            and event - .001 <= now <= event + limit)


def expired(proof, now):
    if (proof is None or proof.failure is not None
            or proof.withdrawal_confirmed is not None or proof.binding is None):
        return False
    event = proof.binding.event_time
    limit = _limit(proof)
    return (type(now) in (int, float) and type(event) in (int, float)
            and math.isfinite(now) and math.isfinite(event) and now > event + limit)
