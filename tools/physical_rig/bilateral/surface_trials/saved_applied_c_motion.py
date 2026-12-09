"""Saved-data C input context at raw acquisition time; no motor I/O.

Call only after the independent physical/raw audit and capture hashes pass.
This supplements, never edits, the old target_active-based motion result.
The motor's actual enabled status remains mandatory. A C software flag read
later at callback time cannot substitute for the transmitted command history.
"""
import bisect
from saved_unloaded_moving_release import BIN, WINDOWS, finite, require, raw_interval

VERSION = 'raw_applied_C_context_v1'
ZERO = '7fff7ff0000007ff'
FIELDS = ('position', 'velocity', 'kp', 'kd', 'torque')
MAX_AGE = .020


def encoded(row):
    """Independent MIT packing, using truncation of the exact source values."""
    bounds = ((-12.5, 12.5, 65535), (-50., 50., 4095),
              (0., 500., 4095), (0., 5., 4095), (-10., 10., 4095))
    codes = []
    for key, (lo, hi, maximum) in zip(FIELDS, bounds):
        value = row[key]
        require(finite(value) and lo <= value <= hi, 'Invalid command value')
        codes.append(int((value-lo)*maximum/(hi-lo)))
    p, v, kp, kd, tr = codes
    require(kp == 164 and kd == 1638 and v == tr == 2047,
            'This contract requires the frozen P164/D1638/zero-feedforward profile')
    return bytes((p >> 8, p & 255, v >> 4, ((v & 15) << 4) | (kp >> 8),
                  kp & 255, kd >> 4, ((kd & 15) << 4) | (tr >> 8), tr & 255)).hex()


def ordered(values, label):
    require(bool(values) and all(finite(v) for v in values) and
            all(a < b for a, b in zip(values, values[1:])), label+' missing or reordered')


def assess(feedback, wire, commands, targets, plan, parent, monitor, producer,
           *, expected_source, expected_protocol, first_zero):
    """Prove all C samples' applied input, then use unchanged motion numbers.

    Source ownership comes from two independent live validators and the
    recorded target stream, tied to the producer by sequence, stamp and values.
    A raw CAN frame has no source ID: an identical frame alone is insufficient.
    Recorded arrival time is never used as the motor acquisition time.
    """
    go = producer['started']
    require(finite(first_zero) and finite(go) and go >= 0 and
            26. <= first_zero-go <= 26.004, 'Invalid fixed-cycle zero origin')
    require(parent['execution_complete'] is True and monitor['success'] is True and
            producer['success'] is True and producer['source'] == expected_source and
            isinstance(expected_source, str) and bool(expected_source), 'Source or completion differs')
    for proof in (parent['c26'], monitor['C26']):
        require(proof['sources']['3'] == expected_source and proof['failure'] is None and
                proof['protocol'] == expected_protocol and proof['plan_started'] == go and
                proof['first_raw_zero'] == first_zero, 'Independent source/zero binding differs')

    # Keep capture order. In particular, do not sort away a backwards C TX.
    tx = [r for r in wire if r['kind'] == 'TX' and r['can_id'] == 3 and
          go <= r['received_steady']*1e-9 <= first_zero]
    ordered([r['received_steady'] for r in tx], 'C TX chronology')
    require(tx[-1]['data_hex'] == ZERO and tx[-1]['received_steady']*1e-9 == first_zero and
            all(r['data_hex'] != ZERO for r in tx[:-1]), 'Missing first zero or earlier zero')
    start = first_zero-.1
    before = [r for r in tx if r['received_steady']*1e-9 <= start]
    require(bool(before), 'No C input before the entire motion interval')
    tx = [before[-1]] + [r for r in tx if start < r['received_steady']*1e-9 < first_zero]
    times = [r['received_steady']*1e-9 for r in tx]
    require(all(b-a <= MAX_AGE for a, b in zip(times, times[1:])) and
            first_zero-times[-1] <= MAX_AGE and start-times[0] <= MAX_AGE,
            'C input stale or incomplete')
    for r in tx:
        require(r['length'] == 8 and not any(r[k] for k in ('fd', 'error', 'extended', 'rtr')),
                'Invalid C TX frame')
        d = bytes.fromhex(r['data_hex'])
        require(len(d) == 8 and ((d[3] & 15) << 8 | d[4]) == 164 and
                (d[5] << 4 | d[6] >> 4) == 1638 and
                (d[2] << 4 | d[3] >> 4) == 2047 and
                ((d[6] & 15) << 8 | d[7]) == 2047,
                'C zero, disable or different input in motion interval')

    source = [r for r in commands if r['phase'] == 'plan' and
              times[0]-MAX_AGE <= r['monotonic_before'] < first_zero]
    ordered([r['monotonic_before'] for r in source], 'Source chronology')
    require(all(b['sequence'] == a['sequence']+1 for a, b in zip(source, source[1:])),
            'Source sequence gap')
    observed = [r for r in targets if r['axis'] == 3]
    ordered([r['sequence'] for r in observed], 'Recorded source sequence')
    indexed = {r['sequence']: r for r in observed}
    plan_times = [float(r['time']) for r in plan]
    ordered(plan_times, 'Frozen plan chronology')
    packed = []
    for cmd in source:
        require(cmd['source'] == expected_source and cmd['axis'] == 3 and
                cmd['message_type'] == 'MotorSetpoint' and cmd['operation'] == 0 and
                cmd['mode'] == 1 and cmd['valid_for'] == .05 and
                cmd['hold_until_lease_expiry'] is False, 'Source command identity differs')
        obs = indexed.get(cmd['sequence'])
        require(obs is not None and obs['client_id'] == expected_source and
                obs['request_id'] == cmd['request_id'] == cmd['sequence'] and
                obs['topic'] == '/motor_3/target' and obs['target']['mode'] == 1 and
                obs['valid_for'] == .05 and obs['hold_until_lease_expiry'] is False and
                obs['header']['stamp'] == dict(sec=cmd['stamp_sec'], nanosec=cmd['stamp_nanosec']),
                'Missing or mismatched independent target')
        elapsed = cmd['sample_elapsed']
        require(finite(elapsed) and 0 <= elapsed <= 26. and
                0 <= cmd['monotonic_before']-(go+elapsed) <= .004,
                'Source sample time differs from fixed plan')
        want = plan[bisect.bisect_right(plan_times, elapsed)-1]
        require(all(cmd[k] == obs['target'][k] == float(want[k]) for k in FIELDS),
                'Command differs from independent target or frozen plan')
        packed.append(encoded(cmd))
    command_times = [r['monotonic_before'] for r in source]
    witness = []
    for t, frame in zip(times, tx):
        last = bisect.bisect_right(command_times, t)
        candidates = [i for i in range(last) if t-command_times[i] <= MAX_AGE and
                      packed[i] == frame['data_hex']]
        require(bool(candidates), 'Applied C frame has no fresh owned plan command')
        i = candidates[-1]
        witness.append(dict(ns=frame['received_steady'], sequence=source[i]['sequence'],
                            command_age_s=t-command_times[i]))

    raw = {}
    for r in wire:
        if r['kind'] != 'RX' or r['can_id'] != 0:
            continue
        t = r['received_steady']*1e-9
        if not start-.001 <= t < first_zero:
            continue
        d = bytes.fromhex(r['data_hex'])
        if len(d) != 8 or d[0] & 15 not in (1, 2, 3) or d[1] == 0 and d[2] in (51, 85, 170):
            continue
        key = (d[0] & 15, r['received_steady'])
        require(key not in raw, 'Duplicate raw sample')
        raw[key] = d
    result, metadata, sample_witness = {}, [], []
    for axis in (1, 2, 3):
        result[str(axis)] = {}
        whole = [r for r in feedback[axis] if start <= r['receive_time'] < first_zero]
        for r in whole:
            ns = round(r['receive_time']*1e9)
            matches = [(ns+j, raw[(axis, ns+j)]) for j in (-1, 0, 1) if (axis, ns+j) in raw]
            require(len(matches) == 1, 'Missing raw acquisition')
            stamp, d = matches[0]
            require(r['_raw'] == dict(ns=stamp, data=d.hex()) and
                    r['_status'] == d[0] >> 4 == 1 and
                    abs(r['native_position']-((d[1] << 8 | d[2])*25/65535-12.5)) < 1e-9 and
                    r['absolute_position_valid'] is True and finite(r['position']),
                    'Raw position/status mismatch or motor inactive')
            if axis == 3:
                i = bisect.bisect_right(times, stamp*1e-9)-1
                require(i >= 0 and 0 <= stamp*1e-9-times[i] <= MAX_AGE,
                        'No active C command at raw acquisition')
                sample_witness.append(dict(feedback_count=r['feedback_count'], raw_ns=stamp,
                                           command_ns=witness[i]['ns'], source_sequence=witness[i]['sequence']))
                if r['target_active'] is not True:
                    metadata.append(dict(feedback_count=r['feedback_count'],
                                         receive_time=r['receive_time'], host_time=r['host_time'],
                                         target_active=r['target_active']))
        for duration, needed, minimum in WINDOWS:
            rows = [r for r in whole if first_zero-duration <= r['receive_time']]
            if axis != 3:
                raw_interval(rows, first_zero, duration, needed, minimum, inclusive_end=False)
            else:
                # The original interval, continuity and count rules; C input is
                # established above for every sample without altering any row.
                require(len(rows) >= minimum, 'Motion interval missing')
                ts = [r['receive_time'] for r in rows]
                require(first_zero-duration <= ts[0] <= first_zero-duration+.004 and
                        ts[-1] < first_zero and 0 <= first_zero-ts[-1] <= .020 and
                        all(0 < b-a <= .020 for a, b in zip(ts, ts[1:])),
                        'Motion acquisition interval outside original window')
                counts = [r['feedback_count'] for r in rows]
                require(all(type(c) is int and c > 0 for c in counts) and
                        all(b == a+1 for a, b in zip(counts, counts[1:])), 'Motion packet count gap')
            bins = (rows[-1]['position']-rows[0]['position'])*(1 if axis == 3 else -1)/BIN
            result[str(axis)][str(duration)] = dict(directed_bins=bins, required_bins=needed,
                first_receive_time=rows[0]['receive_time'], last_receive_time=rows[-1]['receive_time'],
                samples=len(rows), passed=bins >= needed-1e-6)
    return dict(version=VERSION, windows=result,
                passed=all(w['passed'] for a in result.values() for w in a.values()),
                applied_C_context_verified=True, C_wire_witness=witness,
                C_sample_witness=sample_witness, asynchronous_C_metadata=metadata,
                old_strict_score_modified=False, full_usability_qualified=False)
