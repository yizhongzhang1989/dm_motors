"""Read-only live witness for a negative-contact operator STOP experiment.

This uses fresh driver dashboard state, never deferred source/event journals.
It neither enables motors nor certifies stop completion. Original task guards
and raw post-run evidence remain authoritative.
"""
from collections import deque
import json
import math
import time
from urllib.request import urlopen

PORTS = {1: 8081, 2: 8082, 3: 8088}
FRESH_SECONDS = .020
PAIR_SKEW_SECONDS = .005
DWELL_SECONDS = .5
MAX_OBSERVATION_GAP_SECONDS = .050
POSITION_RANGE = 4 * 25 / 65535


def snapshot():
    result = {}
    for axis, port in PORTS.items():
        # Fixed localhost read-only endpoints. No session/control POST exists
        # in this observer, and each read has a finite timeout and size limit.
        with urlopen(f'http://127.0.0.1:{port}/api/state', timeout=.25) as stream:
            data = stream.read(1024 * 1024 + 1)
        if len(data) > 1024 * 1024:
            raise ValueError('Unexpected driver state size')
        result[str(axis)] = json.loads(data)
    return dict(observed_at=time.monotonic(), axes=result)


def evaluate(sample, *, controller_source, c_source, lower_surface,
             contact_clearance):
    if (not controller_source or not c_source or controller_source == c_source
            or not math.isfinite(lower_surface)
            or not math.isfinite(contact_clearance) or not 0 < contact_clearance < .030):
        raise ValueError('Exact sources and selected contact geometry required')
    now = sample['observed_at']
    if not math.isfinite(now):
        raise ValueError('Finite observation clock required')
    reasons, states, receive_times = [], {}, []
    for axis in (1, 2, 3):
        item = sample['axes'][str(axis)]
        state = item['state']
        states[axis] = state
        source = c_source if axis == 3 else controller_source
        numbers = [item['state_time'], state['feedback_receive_time'],
                   state['position'], state['velocity'], state['torque'],
                   state['mos_temperature'], state['rotor_temperature']]
        if not all(type(v) in (float, int) and math.isfinite(v) for v in numbers):
            reasons.append(f'{axis}:nonfinite')
            continue
        receive_times.append(state['feedback_receive_time'])
        if (item['connected'] is not True or state['ready'] is not True
                or state['feedback_fresh'] is not True
                or not 0 <= now-item['state_time'] <= FRESH_SECONDS
                or not 0 <= now-state['feedback_receive_time'] <= FRESH_SECONDS):
            reasons.append(f'{axis}:stale')
        if (state['phase'] != 2 or state['status'] != 1
                or state['target_active'] is not True
                or state['active_source'] != source
                or state['absolute_position_valid'] is not True
                or any(state[k] for k in ('host_fault', 'device_fault', 'simulated', 'output_inhibited'))
                or state['error']):
            reasons.append(f'{axis}:not-selected-active')
        if max(state['mos_temperature'], state['rotor_temperature']) >= (48 if axis == 3 else 50):
            reasons.append(f'{axis}:temperature')
        if abs(state['velocity']) > .05:
            reasons.append(f'{axis}:moving')
    if len(receive_times) != 3 or max(receive_times)-min(receive_times) > PAIR_SKEW_SECONDS:
        reasons.append('pair-skew')
    # This is an experiment trigger witness, not a new force calibration or
    # a replacement for the existing complete contact performance assessment.
    gap = states[2]['position']-lower_surface
    if not (-.05 <= gap <= contact_clearance
            and .10 <= states[1]['torque'] <= .8
            and -.8 <= states[2]['torque'] <= -.10
            and .20 <= states[3]['torque'] <= .65):
        reasons.append('not-loaded-negative-band')
    return dict(eligible=not reasons, reasons=reasons, observed_at=now,
                positions={str(a):s['position'] for a,s in states.items()},
                feedback_counts={str(a):s['feedback_count'] for a,s in states.items()},
                lower_clearance=gap, physical_stop_confirmed=False)


class LoadedDwell:
    def __init__(self):
        self.samples = deque(maxlen=256)

    def observe(self, sample, **selection):
        result = evaluate(sample, **selection)
        now = result['observed_at']
        if not result['eligible']:
            self.samples.clear()
            return dict(result, ready=False, witnessed_seconds=0.)
        if self.samples:
            previous = self.samples[-1]
            if (not 0 < now-previous['observed_at'] <= MAX_OBSERVATION_GAP_SECONDS
                    or any(result['feedback_counts'][a] <= previous['feedback_counts'][a]
                           for a in ('1', '2', '3'))):
                self.samples.clear()
                return dict(result, ready=False, witnessed_seconds=0.,
                            discontinuity=True)
        self.samples.append(result)
        while len(self.samples) > 1 and now-self.samples[1]['observed_at'] >= DWELL_SECONDS:
            self.samples.popleft()
        elapsed = now-self.samples[0]['observed_at']
        spans = {a:max(row['positions'][a] for row in self.samples)
                   -min(row['positions'][a] for row in self.samples)
                 for a in ('1', '2', '3')}
        return dict(result, ready=elapsed >= DWELL_SECONDS and max(spans.values()) <= POSITION_RANGE,
                    witnessed_seconds=elapsed, position_spans=spans,
                    samples=len(self.samples))
