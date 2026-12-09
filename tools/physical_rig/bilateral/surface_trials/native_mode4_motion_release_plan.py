"""Unintegrated finite candidate for a witnessed A/C moving release.

The existing deployed supervisor does not select this plan. It needs its own
source/wire proof and fault-path validation before any hardware execution.
B remains outside this diagnostic; full bilateral qualification is unchanged.
"""
import math
import struct

from saved_unloaded_moving_release import BIN, WINDOWS, raw_interval

MOVE_DISTANCE = .012
MOVE_DURATION = .85
SETTLING_TIME = .1
MOVE_TIME = MOVE_DURATION - SETTLING_TIME
TASK_MAX_VELOCITY = .04
TASK_MAX_ACCELERATION = .25
NATIVE_VELOCITY_CODE = 4
FIRST_CURRENT_CODE = 600
FINAL_CURRENT_CODE = 1
PERIOD = .01
STREAM_TTL = .03
RELEASE_SAMPLES = 6
EARLIEST_WITNESS = .35
LATEST_WITNESS = .45
PHYSICAL_VELOCITY_LIMIT = .1
PHYSICAL_TRAVEL_LIMIT = .015
PHYSICAL_TORQUE_LIMIT = .8


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def move_sample(elapsed):
    """Driver's rest-to-rest quintic plus settling, relative to motor origin."""
    if not finite(elapsed) or not 0 <= elapsed <= MOVE_DURATION:
        raise ValueError('Time outside finite candidate MOVE')
    u = min(1., elapsed / MOVE_TIME)
    position = MOVE_DISTANCE * u**3 * (10 + u*(-15 + 6*u))
    velocity = MOVE_DISTANCE / MOVE_TIME * 30*u*u*(1-u)**2
    return position, velocity


def witness(feedback, end, task_start):
    """Check actual raw-matched A/C samples using the existing AB windows.

    No interpolation or output-encoder substitution. Invalid/missing evidence
    raises; valid but insufficient signed motion returns passed=False. Calling
    this function alone does not establish the independent supervisor's ACK,
    source ownership, physical limits, or motion before the later wire event.
    """
    if not finite(end) or not finite(task_start) or not EARLIEST_WITNESS <= end-task_start <= LATEST_WITNESS:
        raise ValueError('Witness outside finite release opportunity')
    if set(feedback) != {1, 3}:
        raise ValueError('Candidate requires exactly A and C raw histories')
    axes = {}
    latest = []
    for axis in (1, 3):
        axes[str(axis)] = {}
        for duration, needed, minimum in WINDOWS:
            rows = [r for r in feedback[axis] if end-duration <= r['receive_time'] < end]
            raw_interval(rows, end, duration, needed, minimum, inclusive_end=False)
            if not 0 < end-rows[-1]['receive_time'] <= .004:
                raise ValueError('Candidate final feedback older than4ms')
            bins = (rows[-1]['position']-rows[0]['position'])*(1 if axis == 3 else -1)/BIN
            axes[str(axis)][str(duration)] = dict(samples=len(rows), first=rows[0]['receive_time'],
                last=rows[-1]['receive_time'], directed_bins=bins, required_bins=needed,
                passed=bins >= needed-1e-6)
        latest.append(axes[str(axis)]['0.02']['last'])
    if max(latest)-min(latest) > .005:
        raise ValueError('A/C acquisition skew exceeds5ms')
    return dict(passed=all(w['passed'] for a in axes.values() for w in a.values()),
                axes=axes, end=end, full_bilateral_qualified=False)


def release_samples(anchor, first_position, velocity):
    """Six100Hz source targets:600 then five nonzero code1 targets.

    This is deliberately a rapid withdrawal, not the old300ms gradual ramp.
    The caller must separately prove how its first position/velocity derive
    from current observed targets and the current task; this function does
    not grant that handover or permission to stream to a motor.
    """
    if not all(finite(v) for v in (anchor, first_position, velocity)):
        raise ValueError('Nonfinite candidate release input')
    if not 0 <= first_position-anchor <= .010 or not .026 <= velocity <= .030:
        raise ValueError('Candidate handover position or velocity outside bound')
    values = []
    for sequence in range(1, RELEASE_SAMPLES+1):
        elapsed = (sequence-1)*PERIOD
        position = first_position + velocity*elapsed
        q32 = struct.unpack('<f', struct.pack('<f', position))[0]
        if not math.isfinite(q32) or not anchor-1e-6 <= q32 <= anchor+MOVE_DISTANCE+1e-6:
            raise ValueError('Encoded candidate position outside12mrad envelope')
        code = FIRST_CURRENT_CODE if sequence == 1 else FINAL_CURRENT_CODE
        values.append(dict(sequence=sequence, elapsed=elapsed, position=q32,
                           velocity_code=NATIVE_VELOCITY_CODE, current_code=code,
                           valid_for=STREAM_TTL))
    if any(b['position'] <= a['position'] for a,b in zip(values,values[1:])):
        raise ValueError('Float32 positions no longer advance')
    return values
