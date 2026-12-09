"""Wait for the finite B supervisor's own origin evidence while disabled.

This supplements the existing initial discovery and disabled-probe expiry waits.
It does not extend either wait, enable a motor, reset an origin, or change the
motion guard.
"""
import math
import time


def selected_feedback_ready(feedback, axis, now):
    if feedback is None or feedback.motor_id != axis or \
            feedback.absolute_position_valid is not True:
        return False
    values = (now, feedback.receive_time, feedback.position,
              feedback.velocity, feedback.torque)
    if not all(type(value) in (int, float) and math.isfinite(value) for value in values):
        return False
    return 0 <= now - feedback.receive_time < .02


def origin_ready(feedback, axis, now, proved_at):
    return selected_feedback_ready(feedback, axis, now) and \
        type(proved_at) in (int, float) and math.isfinite(proved_at) and \
        now - proved_at >= .1 and feedback.receive_time > proved_at


def feedback_diagnostic(feedback):
    return None if feedback is None else dict(
        motor_id=feedback.motor_id, feedback_count=feedback.feedback_count,
        receive_time=feedback.receive_time, position=feedback.position,
        velocity=feedback.velocity, torque=feedback.torque,
        absolute_position_valid=feedback.absolute_position_valid)


def wait_for_initial_state(rig, result, clock=time.monotonic):
    diagnostic = dict(started=clock(), timeout=10., maximum_ready_age=.02)
    result['initial_state_wait'] = diagnostic

    def ready():
        return rig.fresh() and rig.bilateral is not None and rig.bus is not None and \
            selected_feedback_ready(rig.axis_feedback, rig.axis, clock())

    try:
        # Discovery already has a 10s budget; own feedback must arrive here too.
        rig.wait(ready, 10)
    finally:
        diagnostic.update(finished=clock(), ready=ready(),
                          feedback=feedback_diagnostic(rig.axis_feedback))


def wait_for_origin(rig, proved_at, result, clock=time.monotonic):
    diagnostic = dict(started=clock(), proved_at=proved_at, timeout=.2,
                      expiry_interval=.1, maximum_ready_age=.02)
    result['origin_ready_wait'] = diagnostic
    try:
        # Keep the original .2s wait budget and .1s disabled-probe expiry.
        rig.wait(lambda: origin_ready(rig.axis_feedback, rig.axis, clock(), proved_at), .2)
    finally:
        now = clock()
        feedback = rig.axis_feedback
        diagnostic.update(finished=now, ready=origin_ready(feedback, rig.axis, now, proved_at),
                          feedback=feedback_diagnostic(feedback))
