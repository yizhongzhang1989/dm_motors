"""Additional saved raw-packet audit for the 100 ms motion witness.

Run only after the original event audit, raw/typed joins and source checks.
Recorder callback times never stand in for either supervisor's arrivals.
"""
import copy
import math

from contact_release_trigger import POSITION_BIN


def derive(base_moving_event):
    def moving_event(parent, monitor, producer, feedback, events, face):
        result = base_moving_event(parent, monitor, producer, feedback, events, face)
        event = parent['moving_release_event']
        stamp = event['host_time']
        sign = 1 if face == 'lower' else -1
        intervals = {}

        def require(ok, message):
            if not ok:
                raise ValueError('Saved persistence: '+message)

        for axis in (1, 2, 3):
            last = event['axes'][str(axis)]['last_feedback_count']
            rows = [r for r in feedback[axis] if
                    stamp-.100 <= r['receive_time'] <= stamp and r['feedback_count'] <= last]
            require(40 <= len(rows) <= 128 and rows[-1]['feedback_count'] == last,
                    'missing100ms packet interval')
            require(stamp-rows[0]['receive_time'] >= .095 and
                    stamp-rows[-1]['receive_time'] < .005, 'short or stale100ms coverage')
            require(all('_raw' in r and r['_status'] == 1 and
                        r['absolute_position_valid'] is True and r['target_active'] is True and
                        math.isfinite(r['position']) for r in rows), 'inactive or unmatched raw packet')
            require(all(b['feedback_count'] == a['feedback_count']+1 and
                        0 < b['receive_time']-a['receive_time'] < .020 for a,b in zip(rows,rows[1:])),
                    'noncontiguous100ms packet interval')
            delta = rows[-1]['position']-rows[0]['position']
            require((sign if axis != 3 else -sign)*delta >= 2*POSITION_BIN-1e-8,
                    'two inward position bins absent')
            intervals[str(axis)] = dict(first_sequence=rows[0]['feedback_count'],
                last_sequence=rows[-1]['feedback_count'], samples=len(rows),
                first_receive_time=rows[0]['receive_time'],
                last_receive_time=rows[-1]['receive_time'], delta_mrad=delta*1000)
        for name, proof in [('parent', parent['c26']), ('monitor', monitor['C26'])]:
            verified = proof['release_binding']['verified']
            require(verified.get('motion_persistence') == intervals,
                    name+'100ms witness differs from raw capture')
            # Original audit checks independent arrival of each last packet;
            # the bound observer implementation validates monotonically ordered
            # arrivals and all older packets <= verified_at, within event+4ms.
        result['raw_motion_persistence'] = copy.deepcopy(intervals)
        return result
    return moving_event
