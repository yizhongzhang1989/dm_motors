"""Join snapshot feedback counters without equating a clamped clock to wire RX."""
import bisect
import math


def join(states, frames, allow_cycle_clamp=False, mapping=None):
    times = [t for t, _ in frames]
    assert times and all(a < b for a, b in zip(times, times[1:]))
    exact, unmatched, offsets = [], [], set()
    for row in states:
        value = row['value']
        stamp = round(value['feedback_receive_time']*1e9)
        index = bisect.bisect_left(times, stamp)
        choices = [i for i in (index-1, index) if 0 <= i < len(times) and abs(times[i]-stamp) <= 3]
        assert len(choices) <= 1
        if choices:
            index = choices[0]
            offsets.add(index-value['feedback_count'])
            exact.append((value['feedback_count'], index, row))
        else:
            unmatched.append(row)
    assert len(offsets) == 1, 'Raw loss/counter mapping ambiguous'
    offset = offsets.pop()
    assert not unmatched or allow_cycle_clamp, 'Snapshot timestamp has no exact raw acquisition'
    counts = [count for count, _, _ in exact]
    assert all(a <= b for a, b in zip(counts, counts[1:]))
    coordinate_offset = None
    def decode(index, value):
        data = frames[index][1]['data']
        position = ((data[1] << 8) | data[2])*2*mapping['pmax']/65535-mapping['pmax']
        velocity = ((data[3] << 4) | (data[4] >> 4))*2*mapping['vmax']/4095-mapping['vmax']
        torque = (((data[4] & 15) << 8) | data[5])*2*mapping['tmax']/4095-mapping['tmax']
        assert data[0] & 15 == value['motor_id'] and data[0] >> 4 == value['status']
        assert abs(velocity-value['velocity']) < 1e-12 and abs(torque-value['torque']) < 1e-12
        return value['position']-position, position
    if allow_cycle_clamp and mapping is not None and 'pmax' in mapping:
        assert mapping['direction'] == 1 and all(math.isfinite(mapping[k]) and mapping[k] > 0 for k in ('pmax', 'vmax', 'tmax'))
        decoded = [decode(index, row['value']) for _, index, row in exact]
        coordinate_offset = decoded[0][0]
        # A fixed absolute-coordinate offset, inferred only from exact-time
        # anchors and checked against every one, is a coordinate conversion.
        # This is not a position/force fit or an enlarged motion tolerance.
        assert all(abs(offset-coordinate_offset) < 1e-9 for offset, _ in decoded), 'Snapshot coordinate mapping changed'
        assert max(p for _, p in decoded)-min(p for _, p in decoded) < .4, 'Snapshot mapping crosses encoder wrap/range'
    clamps = []
    for row in unmatched:
        value = row['value']; count = value['feedback_count']; index = count+offset
        assert 0 < index < len(times)
        stamp = round(value['feedback_receive_time']*1e9)
        assert times[index-1] <= stamp < times[index] <= row['host_ns']
        assert row['host_ns']-stamp < 20_000_000
        lower = bisect.bisect_left(counts, count)-1
        upper = bisect.bisect_right(counts, count)
        assert 0 <= lower < upper < len(exact), 'Clamp lacks two distinct exact counter anchors'
        before, after = exact[lower], exact[upper]
        assert before[0] < count < after[0] and before[1] < index < after[1]
        if coordinate_offset is not None:
            decoded_offset, position = decode(index, value)
            assert abs(decoded_offset-coordinate_offset) < 1e-9, 'Clamped snapshot payload differs from counter-matched raw frame'
            assert before[2]['value']['target_active'] == value['target_active'] == after[2]['value']['target_active']
            assert abs(position-(value['position']-coordinate_offset)) < 1e-9
            clamps.append(dict(feedback_count=count, snapshot_receive_ns=stamp,
                               raw_receive_ns=times[index], difference_ns=times[index]-stamp,
                               before_count=before[0], after_count=after[0], payload_decoded=True))
            continue
        # Position must remain the same raw code and typed value between exact
        # anchors. For noisy velocity/effort, a bound mapping must independently
        # decode all three payloads; a nearby timestamp alone is never enough.
        payloads = [frames[i][1]['data'] for i in (before[1], index, after[1])]
        assert payloads[0][:3] == payloads[1][:3] == payloads[2][:3]
        for key in ('motor_id', 'status', 'position', 'target_active'):
            assert before[2]['value'][key] == value[key] == after[2]['value'][key]
        if mapping is None:
            assert payloads[0] == payloads[1] == payloads[2]
            for key in ('velocity', 'torque'):
                assert before[2]['value'][key] == value[key] == after[2]['value'][key]
        else:
            assert mapping['direction'] == 1 and mapping['vmax'] > 0 and mapping['tmax'] > 0
            for data, state in zip(payloads, (before[2]['value'], value, after[2]['value'])):
                velocity = ((data[3] << 4) | (data[4] >> 4))*2*mapping['vmax']/4095-mapping['vmax']
                torque = (((data[4] & 15) << 8) | data[5])*2*mapping['tmax']/4095-mapping['tmax']
                assert abs(velocity-state['velocity']) < 1e-12 and abs(torque-state['torque']) < 1e-12
                assert data[0] & 15 == state['motor_id']
        assert frames[index][1]['data'][0] >> 4 == value['status']
        clamps.append(dict(feedback_count=count, snapshot_receive_ns=stamp,
                           raw_receive_ns=times[index], difference_ns=times[index]-stamp,
                           before_count=before[0], after_count=after[0]))
    mapped = [(r['value']['feedback_count'], r['value']['feedback_count']+offset) for r in states]
    assert all(0 <= index < len(times) for _, index in mapped)
    assert all(a[0] <= b[0] and b[0]-a[0] == b[1]-a[1] for a, b in zip(mapped, mapped[1:]))
    return dict(states=len(states), exact_timestamp_states=len(exact), counter_to_raw_offset=offset,
                absolute_coordinate_offset=coordinate_offset,
                cycle_clamped_states=clamps, state_counter_raw_increments_exact=True)
