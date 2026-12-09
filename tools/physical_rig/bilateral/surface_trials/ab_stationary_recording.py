"""One recording receipt after initial quiet, with quiet checked while waiting.

The caller supplies the original stationary predicate and guarded wait. There
is no second qualification request, refreshed receipt, or extended deadline.
"""
import math
import time

from ab_recording_barrier import qualify_recording
from ac_recorder_arm import validate_ack


def qualify_stationary_recording(recorder, wait, stationary, deadline,
                                 clock=time.monotonic):
    if not math.isfinite(deadline) or clock() >= deadline:
        raise ValueError('Stationary recording startup deadline expired')
    wait(stationary, deadline)

    def wait_with_stationary(predicate, receipt_deadline):
        def both_ready():
            quiet = stationary()
            recorded = predicate()
            return quiet and recorded
        wait(both_ready, min(deadline, receipt_deadline))

    ack = qualify_recording(recorder, wait_with_stationary, clock)
    if not stationary():
        raise ValueError('Stationary window lost during recording qualification')
    validate_ack(ack, ack['request_sent'], clock())
    return ack
