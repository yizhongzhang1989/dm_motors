"""Independent saved-event checks after raw codec/source matching has passed.

These functions do not run the online detector. They cannot replace the raw
source, effort, first-zero/ACK, FD or disabled-tail audit. A clock fallback is
explicitly distinguished from witnessed motion and actual pre-zero movement.
"""
import math

PROTOCOL = 'motion_triggered_unloaded26_v1'
BIN = 25 / 65535
WINDOWS = ((.02, 1, 5), (.1, 4, 31))


def require(value, message):
    if not value:
        raise ValueError(message)


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def endpoint(parent, monitor, producer):
    require(parent['execution_complete'] is True and monitor['success'] is True,
            'Complete parent and independent monitor required')
    start, end = producer['started'], producer['release_trigger']
    require(finite(start) and start >= 0 and finite(end) and producer['success'] is True and
            producer['planned_duration'] == 26. and producer['release_protocol'] == PROTOCOL and
            parent['start'] == start, 'Producer protocol or START differs')
    require(all(finite(producer[k]) for k in ('release_received', 'ended')) and
            end <= producer['release_received'] <= producer['ended'] <= end+.004,
            'Producer receipt/end exceeded4ms')
    moving = producer['reason'] == 'moving_release'
    require((moving and start+23.5 <= end < start+25.9) or
            (producer['reason'] == 'no_motion_before_fixed_end' and end == start+26.),
            'Selected endpoint outside finite protocol')
    event = parent.get('moving_release_event')
    if moving:
        require(type(event) is dict and set(event) == {'protocol', 'host_time', 'relative_time', 'axes'} and
                event['protocol'] == PROTOCOL and event['host_time'] == end and
                event['relative_time'] == end-start, 'Saved parent motion event differs')
    else:
        require(event is None and parent.get('moving_release_dispatched') is None,
                'Clock fallback cannot claim a motion dispatch')
    for proof in (parent['c26'], monitor['C26']):
        require(proof['protocol'] == PROTOCOL and proof['failure'] is None and
                proof['plan_started'] == start, 'Independent protocol/START differs')
        b = proof['release_binding']
        require(b['protocol'] == PROTOCOL and b['failure'] is None and b['event_time'] == end and
                b['fallback'] is (not moving) and finite(b['first_transition']) and
                end <= b['first_transition'] <= end+.004, 'Independent endpoint transition differs')
        v = b['verified']
        if moving:
            require(b['proposal'] == event and type(v) is dict and
                    set(v) == {'protocol', 'motion_witness', 'event', 'verified_at', 'packets'} and
                    v['protocol'] == PROTOCOL and v['motion_witness'] is True and v['event'] == event and
                    finite(b['proposal_arrival']) and finite(v['verified_at']) and
                    end <= b['proposal_arrival'] <= v['verified_at'] <= end+.004,
                    'Independent motion binding differs or exceeded4ms')
        else:
            require(b['proposal'] is None and b['proposal_arrival'] is None and
                    v == dict(protocol=PROTOCOL, motion_witness=False, started=start, endpoint=end),
                    'Fallback contains an unsupported motion witness')
    return dict(start=start, end=end, motion_witness=moving)


def raw_interval(rows, end, duration, needed, minimum, *, inclusive_end):
    require(len(rows) >= minimum and all('_raw' in r and r['_status'] == 1 and
            r['absolute_position_valid'] is True and r['target_active'] is True and
            finite(r['position']) and finite(r['receive_time']) for r in rows),
            'Motion interval is missing, inactive or not raw matched')
    times = [r['receive_time'] for r in rows]
    require(end-duration <= times[0] <= end-duration+.004 and
            (times[-1] <= end if inclusive_end else times[-1] < end) and
            0 <= end-times[-1] <= .020 and all(0 < b-a <= .020 for a, b in zip(times, times[1:])),
            'Motion acquisition interval outside original window')
    counts = [r['feedback_count'] for r in rows]
    require(all(type(c) is int and c > 0 for c in counts) and
            all(b == a+1 for a, b in zip(counts, counts[1:])), 'Motion packet count gap')


def moving_event(parent, monitor, producer, feedback, events):
    result = endpoint(parent, monitor, producer)
    require(result['motion_witness'], 'Clock fallback is not a moving event')
    event = parent['moving_release_event']
    end = result['end']
    require(finite(parent['moving_release_dispatched']) and
            end <= parent['moving_release_dispatched'] <= end+.004, 'Parent dispatch exceeded4ms')
    dispatch = [r for r in events if r['type'] == 'C_MOVING_RELEASE_DISPATCH']
    require(len(dispatch) == 1 and dispatch[0]['witness'] == event and finite(dispatch[0]['time']) and
            end <= dispatch[0]['time'] <= end+.004, 'Missing, repeated or late dispatch record')
    require(type(event['axes']) is dict and set(event['axes']) == {'1', '2', '3'}, 'All motion axes required')
    for proof in (parent['c26'], monitor['C26']):
        require(set(proof['release_binding']['verified']['packets']) == {'1', '2', '3'},
                'Independent packet proof axes differ')
    indexed = {axis: {r['feedback_count']: r for r in feedback[axis]} for axis in (1, 2, 3)}
    require(all(len(indexed[a]) == len(feedback[a]) for a in indexed), 'Duplicate saved feedback count')
    intervals, arrivals, acquisitions = {}, [], []
    for axis in (1, 2, 3):
        claim = event['axes'][str(axis)]
        require(type(claim) is dict and set(claim) == {'last_feedback_count', 'latest_receive_time', 'latest_host_time', 'windows'},
                'Axis claim schema differs')
        last = claim['last_feedback_count']
        require(type(last) is int and last > 0 and finite(claim['latest_receive_time']) and
                finite(claim['latest_host_time']) and
                claim['latest_receive_time'] <= claim['latest_host_time'] <= end and
                0 <= end-claim['latest_receive_time'] <= .020 and end-claim['latest_host_time'] <= .008,
                'Latest packet acquisition/arrival differs')
        arrivals.append(claim['latest_host_time']); acquisitions.append(claim['latest_receive_time'])
        require(type(claim['windows']) is dict and set(claim['windows']) == {'0.02', '0.1'}, 'Both motion windows required')
        intervals[str(axis)] = {}
        for duration, needed, minimum in WINDOWS:
            w = claim['windows'][str(duration)]
            require(type(w) is dict and set(w) == {'first_feedback_count', 'samples', 'first_receive_time', 'last_receive_time', 'directed_bins'},
                    'Motion window schema differs')
            first, count = w['first_feedback_count'], w['samples']
            require(type(first) is int and first > 0 and type(count) is int and minimum <= count <= 128 and
                    last-first+1 == count, 'Selected motion packet interval differs')
            rows = [indexed[axis].get(seq) for seq in range(first, last+1)]
            require(all(r is not None for r in rows), 'Selected packet absent from capture')
            raw_interval(rows, end, duration, needed, minimum, inclusive_end=True)
            bins = (rows[-1]['position']-rows[0]['position'])*(1 if axis == 3 else -1)/BIN
            require(bins >= needed-1e-6 and bins == w['directed_bins'] and
                    rows[0]['receive_time'] == w['first_receive_time'] and
                    rows[-1]['receive_time'] == w['last_receive_time'] == claim['latest_receive_time'],
                    'Raw-backed motion differs from event')
            for label, proof in (('parent', parent['c26']), ('monitor', monitor['C26'])):
                v = proof['release_binding']['verified']
                require(set(v['packets'][str(axis)]) == {'0.02', '0.1'}, 'Independent window set differs')
                pair = v['packets'][str(axis)][str(duration)]
                require(set(pair) == {'first_sequence', 'last_sequence', 'independent_last_arrival', 'directed_bins'} and
                        pair['first_sequence'] == first and pair['last_sequence'] == last and pair['directed_bins'] == bins,
                        'Independent observer selected a different raw interval')
                arrival = pair['independent_last_arrival']
                require(finite(arrival) and rows[-1]['receive_time'] <= arrival <= v['verified_at'],
                        'Independent packet arrival differs')
                if label == 'parent':
                    require(arrival == claim['latest_host_time'], 'Parent packet arrival differs from its event')
            intervals[str(axis)][str(duration)] = dict(first=first, last=last, directed_bins=bins)
    require(max(arrivals) == end and max(acquisitions)-min(acquisitions) <= .005,
            'Event decision clock or acquisition skew differs')
    return dict(result, raw_intervals=intervals, actual_pre_zero_motion_audit_required=True)


def actual_pre_zero_motion(feedback, first_raw_zero):
    require(finite(first_raw_zero) and first_raw_zero >= 0, 'Invalid actual first-zero time')
    result = {}
    for axis in (1, 2, 3):
        result[str(axis)] = {}
        for duration, needed, minimum in WINDOWS:
            rows = [r for r in feedback[axis] if first_raw_zero-duration <= r['receive_time'] < first_raw_zero]
            raw_interval(rows, first_raw_zero, duration, needed, minimum, inclusive_end=False)
            bins = (rows[-1]['position']-rows[0]['position'])*(1 if axis == 3 else -1)/BIN
            result[str(axis)][str(duration)] = dict(directed_bins=bins, required_bins=needed,
                first_receive_time=rows[0]['receive_time'], last_receive_time=rows[-1]['receive_time'],
                samples=len(rows), passed=bins >= needed-1e-6)
    return dict(windows=result, passed=all(w['passed'] for a in result.values() for w in a.values()))
