"""Validate one recording receipt on arrival, then require fresh quiet at START.

The receipt certifies the recording history at its acquisition time. Its original
20 ms arrival checks remain unchanged. A brief loss of quiet can be followed by
a new complete quiet window within the original 200 ms transaction, without
revalidating old acquisition times as if they were current feedback. No second
request, counter reset, replacement receipt or extended deadline is allowed.
"""
import copy
import math
import time

from ac_recorder_arm import validate_ack


def validate_stationary_ack(ack, now, stationary):
    received = ack.get('coordinator_received_at')
    deadline = ack.get('coordinator_start_deadline')
    sent = ack.get('request_sent')
    if not all(type(v) in (int, float) and math.isfinite(v)
               for v in (received, deadline, sent, now)):
        raise ValueError('Missing finite recording transaction clocks')
    if not sent <= received <= now < deadline <= sent + .2:
        raise ValueError('Original stationary recording transaction expired')
    # Check the original receipt exactly as it was received. Current motor
    # freshness and velocity are independently required by stationary().
    validate_ack(ack, sent, received)
    if not stationary():
        raise ValueError('Fresh stationary window required immediately before START')
    return True


def qualify_stationary_recording(recorder, wait, stationary, deadline,
                                 clock=time.monotonic):
    if not math.isfinite(deadline) or clock() >= deadline:
        raise ValueError('Stationary recording startup deadline expired')
    wait(stationary, deadline)
    kinds = ('ARM_RECORDING_QUALIFIED', 'ARM_RECORDING_REJECTED')
    if any(row.get('type') in kinds for row in recorder.rows):
        raise ValueError('Recording qualification was already consumed')
    sent = clock()
    transaction_deadline = min(deadline, sent + .2)
    recorder.send('QUALIFY ' + repr(sent) + '\n')
    accepted = None
    original_reply = None

    def both_ready():
        nonlocal accepted, original_reply
        now = clock()
        if now >= transaction_deadline:
            raise ValueError('Original stationary recording transaction expired')
        replies = [row for row in recorder.rows if row.get('type') in kinds]
        if len(replies) > 1:
            raise ValueError('Duplicate recording qualification reply')
        if accepted is not None and not replies:
            raise ValueError('Recording receipt disappeared after validation')
        if replies:
            if replies[0]['type'] == 'ARM_RECORDING_REJECTED':
                raise ValueError('Recorder refused START: ' + repr(replies[0]))
            if accepted is None:
                validate_ack(replies[0], sent, now)
                original_reply = copy.deepcopy(replies[0])
                accepted = copy.deepcopy(original_reply)
                accepted['coordinator_received_at'] = now
                accepted['coordinator_start_deadline'] = transaction_deadline
            elif replies[0] != original_reply:
                raise ValueError('Recording receipt changed after validation')
        quiet = stationary()
        return accepted is not None and quiet

    wait(both_ready, transaction_deadline)
    if accepted is None:
        raise ValueError('Recording qualification missing after wait')
    validate_stationary_ack(accepted, clock(), stationary)
    return accepted
