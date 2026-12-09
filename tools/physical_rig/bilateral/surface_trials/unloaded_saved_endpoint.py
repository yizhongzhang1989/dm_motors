"""Saved fixed26 endpoint identity; motion remains a separate performance test."""
import math


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def fixed_endpoint(parent, monitor, producer, events, face):
    require(face == 'unloaded', 'Explicit unloaded protocol required')
    start = parent['start']
    require(finite(start) and start >= 0, 'Invalid fixed26 START')
    end = start + 26.
    require(producer['started'] == start and producer['planned_duration'] == 26. and
            producer['release_protocol'] == 'unloaded_fixed26_v1' and
            producer['release_trigger'] == end and producer['success'] is True and
            producer['reason'] == 'fixed_plan_end', 'Producer fixed26 endpoint differs')
    require(all(finite(producer[k]) and end <= producer[k] <= end + .004
                for k in ('release_received', 'ended')) and
            producer['release_received'] <= producer['ended'], 'Producer endpoint dispatch outside4ms')
    require(parent.get('moving_release_event') is None and
            parent.get('moving_release_dispatched') is None and
            not any(r['type'] in ('C_MOVING_RELEASE_DISPATCH', 'C_RELEASE') for r in events),
            'Fixed26 run cannot claim moving-event dispatch')
    observers = {}
    for label, proof in (('parent', parent['c26']), ('monitor', monitor['C26'])):
        bound = proof['release_binding']
        require(proof['failure'] is None and proof['plan_started'] == start and
                proof['protocol'] == bound['protocol'] == 'unloaded_fixed26_v1' and
                bound['failure'] is None and bound['event_time'] == end and
                bound['verified'] == dict(protocol='unloaded_fixed26_v1', started=start,
                                         endpoint=end, motion_witness=False),
                'Independent fixed26 binding differs')
        transition = bound['first_transition']
        require(finite(transition) and end <= transition <= end + .004,
                'Independent source transition outside endpoint4ms')
        observers[label] = dict(first_transition=transition)
    return dict(start=start, end=end, motion_witness=False, observers=observers,
                scope='Fixed endpoint identity only; source ACK/raw-zero/FD and motion are separate evidence.')
