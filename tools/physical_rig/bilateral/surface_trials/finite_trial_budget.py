"""Admission across source, supervisors, broker and recorder; no motor I/O.

The caller must bind these values to the current process parameters. Trial boot
must precede the broker's first active command, so its total deadline is the
conservative bound. This check never changes a timeout or renews a finite trial.
"""
import math


def check(*, source, active, stop, total, process, recorder, finish_reserve,
          broker, driver, release=5., c_disable=.190, disabled_tail=2.):
    values = locals().copy()
    if any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0
           for v in values.values()):
        raise ValueError('All finite trial durations must be positive')
    if source + c_disable + release > active:
        raise ValueError('Source and complete release exceed active window')
    if not active <= stop or stop + disabled_tail > total:
        raise ValueError('STOP and disabled evidence do not fit total window')
    if total > broker or total > driver:
        raise ValueError('Trial exceeds current broker or driver finite duration')
    if total > process or process + finish_reserve > recorder:
        raise ValueError('Process and recorder closure do not fit')
    return dict(passed=True, durations=values,
                broker_margin_after_STOP_and_tail=broker-stop-disabled_tail,
                scope='Bound finite duration compatibility; no physical qualification')
