"""Bound a ROS publication stamp in steady time using a paired clock sample.

Callback arrival is a separate observation. It must not be combined with a ROS
clock sampled later after conversion work. The actual CAN-zero deadline remains
independent; this interval only expresses host clock conversion uncertainty.
"""
import math
import time

MAX_CLOCK_SPAN_NS = 50_000
MAX_SOURCE_AGE_NS = 20_000_000


def capture(row, ros_now_ns, steady_ns=time.monotonic_ns):
    before = steady_ns()
    current = ros_now_ns()
    after = steady_ns()
    row.update(source_now_ns=current, source_clock_before_ns=before,
               source_clock_after_ns=after)


def publication_interval(row):
    stamp, current, before, after = (row[k] for k in (
        'source_stamp_ns', 'source_now_ns', 'source_clock_before_ns',
        'source_clock_after_ns'))
    if not all(type(v) is int and v > 0 for v in (stamp, current, before, after)):
        raise ValueError('Invalid paired source clock fields')
    age = current - stamp
    if not 0 <= age < MAX_SOURCE_AGE_NS:
        raise ValueError('Future or stale publication stamp')
    if not 0 <= after - before <= MAX_CLOCK_SPAN_NS:
        raise ValueError('Source clock pair reversed or wider than50us')
    return dict(lower=(before-age)*1e-9, upper=(after-age)*1e-9,
                uncertainty_ns=after-before)


def overlaps(interval, event, raw_zero):
    if not all(math.isfinite(v) for v in (event, raw_zero)) or event > raw_zero:
        raise ValueError('Invalid actual event/zero window')
    return interval['lower'] <= raw_zero and interval['upper'] >= event
