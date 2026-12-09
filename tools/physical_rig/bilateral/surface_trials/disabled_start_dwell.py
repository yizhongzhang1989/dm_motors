"""Observe a selected disabled dwell before the existing finite B ENABLE.

The clock is host monotonic time. This measures a ready-state dwell, not time
since an unobserved physical stop. No motor operation is issued here.
"""
import math
import time

from single_axis_origin import selected_feedback_ready, feedback_diagnostic


def selected_dwell(value):
    if type(value) is not int or value not in (0, 10, 60):
        raise ValueError('Select an explicit disabled ready dwell of 0, 10 or 60 seconds')
    return value


def wait_disabled_dwell(rig, seconds, identities, fields, baseline_fn, problem_fn,
                        result, clock=time.monotonic):
    seconds = selected_dwell(seconds)
    started = clock()
    diagnostic = dict(requested_seconds=seconds, started=started, completed=False,
                      maximum_position_span=.003, maximum_feedback_age=.02,
                      maximum_pump_gap=.02, snapshots_checked=0)
    result['disabled_ready_dwell'] = diagnostic
    baseline = baseline_fn(rig.bilateral)
    previous = started
    origin = low = high = None
    try:
        while True:
            now = clock()
            if not math.isfinite(now) or not 0 <= now - previous < .02:
                raise RuntimeError('Disabled dwell observation gap or clock regression')
            previous = now
            rig.check_probe_off()
            if {child['name'] for child in rig.children} != {'producer', 'recorder'} or any(
                    child['process'].poll() is not None for child in rig.children):
                raise RuntimeError('Disabled dwell producer or recorder is absent or exited')
            if not rig.probe_watch:
                raise RuntimeError('Disabled dwell requires the active disabled-wire proof')
            if not 0 <= now - rig.received.get('bilateral', 0.) < .1:
                raise RuntimeError('Disabled dwell controller became stale')
            problem = problem_fn(rig.bilateral, baseline)
            if problem:
                raise RuntimeError(problem)
            if any(tuple(getattr(state, field) for field in fields) != identities[a]
                   for a, state in rig.states.items()):
                raise RuntimeError('Disabled dwell motor identity changed')
            feedback = rig.axis_feedback
            if not selected_feedback_ready(feedback, rig.axis, now):
                raise RuntimeError('Disabled dwell lacks fresh selected-axis feedback')
            position = feedback.position
            if origin is None:
                origin = low = high = position
                diagnostic['initial_feedback'] = feedback_diagnostic(feedback)
            low, high = min(low, position), max(high, position)
            if high - low > .003 or abs(feedback.velocity) > .1:
                raise RuntimeError('Disabled dwell is not stationary')
            diagnostic.update(snapshots_checked=diagnostic['snapshots_checked'] + 1,
                              position_low=low, position_high=high,
                              final_feedback=feedback_diagnostic(feedback))
            if now - started >= seconds:
                diagnostic['completed'] = True
                return
            rig.pump()
    finally:
        diagnostic.update(finished=clock(), elapsed=clock() - started)
