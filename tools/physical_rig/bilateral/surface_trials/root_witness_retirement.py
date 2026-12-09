"""Classify archival witness exit after independently completed disabled tails.

This classification never turns a failed motion protocol into a successful one.
"""
import math


def tail_ready(events):
    for row in events:
        if row.get('type') not in ('NORMAL_TAIL_READY', 'FAULT_TAIL_READY'):
            continue
        values = (row.get('time'), row.get('tail_finished'))
        if (all(type(v) in (int, float) and math.isfinite(v) for v in values)
                and 0 < values[1] <= values[0]):
            return True
    return False


def _sealed_tail(proof):
    values = [proof.get(k) for k in ('tail_started', 'tail_finished', 'sealed_at', 'duration')]
    if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
        return False
    start, finish, sealed, duration = values
    return (proof.get('failure') is None and 0 < start <= finish <= sealed
            and duration >= 2. and finish - start >= 2.)


def classify(parent, witness, outcome, epoch):
    monitor = parent.get('monitor_result', {})
    common = (parent.get('parent_stop_confirmed') is True
              and monitor.get('stop_confirmed') is True
              and parent.get('lease_retirement', {}).get('success') is True
              and monitor.get('lease_retirement', {}).get('success') is True
              and _sealed_tail(parent.get('parent_disabled_proof', {}))
              and _sealed_tail(monitor.get('disabled_proof', {})))
    if not common:
        return None
    end, closed = parent.get('disabled_observation_end'), witness.get('closed')
    if not (type(end) in (int, float) and math.isfinite(end)
            and type(closed) in (int, float) and math.isfinite(closed)
            and closed >= end
            and end >= parent['parent_disabled_proof']['sealed_at']
            and witness.get('passed') is False
            and witness.get('error') == "RuntimeError('broker witness error')"
            and witness.get('epoch') == epoch
            and outcome.get('reaped') is True and outcome.get('returncode') == 1):
        return None
    status = witness.get('status')
    if not status:
        return None
    last = status[-1].get('value', {})
    if not (last.get('ready') is False and last.get('observer_dropped') == 0
            and 'heartbeat expired' in last.get('error', '').lower()):
        return None
    if (parent.get('execution_complete') is True and not parent.get('failure')
            and monitor.get('success') is True and not monitor.get('failure')):
        return 'normal_retirement'
    if (parent.get('execution_complete') is False and parent.get('failure')
            and monitor.get('success') is False and monitor.get('failure')):
        return 'fault_retirement_protocol_still_failed'
    return None
