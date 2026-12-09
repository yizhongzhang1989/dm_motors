"""Join exact pose replay to independent raw captures and recorded requests.

This saved-data check is one required component. It never replaces normal
startup/STOP, whole disabled-tail proof, or restoration and fresh pose checks.
"""
from pathlib import Path
import bisect
import json
import math
from audit_feedback_pose_trace import checked, reference, require
from ac_raw_capture import decode_capture
from signed_loading_audit import verify_guards
from feedback_pose_release import RawArrival

BIN = 25/65535
ZERO = bytes.fromhex('7fff7ff0000007ff')
FD = bytes.fromhex('fffffffffffffffd')
FC = bytes.fromhex('fffffffffffffffc')


def request_codes(row):
    return (int((row['position']+12.5)*65535/25), int((row['velocity']+50)*4095/100),
            int(row['kp']*4095/500), int(row['kd']*4095/5), int((row['torque']+10)*4095/20))


def wire_codes(b):
    require(len(b) == 8, 'Eight-byte native target required')
    return (int.from_bytes(b[:2], 'big'), (b[2] << 4) | (b[3] >> 4), ((b[3] & 15) << 8) | b[4],
            (b[5] << 4) | (b[6] >> 4), ((b[6] & 15) << 8) | b[7])


def native_output(raw, commands, go, zero):
    requests = {}
    for c in commands:
        if c['phase'] != 'neutral':
            requests.setdefault(request_codes(c), []).append(c['monotonic_before'])
    events = []
    for frame in raw['tx']:
        if frame['can_id'] == 3:
            events.append((frame['received_steady'], 0, bytes.fromhex(frame['data_hex'])))
    for frame in raw['rx']:
        r = compact(frame)
        if r and r['axis'] == 3:
            events.append((r['ns'], 1, r))
    latest = None
    maximum = 0.
    joined = 0
    for ns, kind, value in sorted(events):
        stamp = ns*1e-9
        if kind == 0:
            if value == FD:
                latest = None
            elif value == FC:
                continue
            else:
                codes = wire_codes(value)
                if value != ZERO:
                    require(stamp < zero, 'C effort returned after source zero')
                    times = requests.get(codes, [])
                    i = bisect.bisect_right(times, stamp)-1
                    require(i >= 0 and 0 <= stamp-times[i] < .050,
                            'Actual C native tuple has no fresh recorded source request')
                    joined += 1
                latest = (stamp, codes)
        elif go <= stamp < zero:
            require(latest is not None and 0 <= stamp-latest[0] < .020,
                    'Missing fresh C native command during active preparation')
            _, (p, v, kp, kd, ff) = latest
            estimate = kp*500/4095*((p-value['code'])*BIN)+kd*5/4095*(v*100/4095-50-value['velocity'])+ff*20/4095-10
            require(value['status'] == 1 and abs(value['velocity']) <= .5 and max(value['mos'], value['rotor']) < 48
                    and abs(estimate) <= .8, 'Independent C active lifecycle or complete native effort exceeded')
            maximum = max(maximum, abs(estimate))
    require(joined > 0, 'No actual C source output joined')
    return dict(wire_targets_joined=joined, maximum_complete_native_effort_Nm=maximum)


def compact(frame):
    b = bytes.fromhex(frame['data_hex'])
    if frame['can_id'] != 0 or len(b) != 8 or b[0] & 15 not in (1, 2, 3):
        return None
    if b[1] == 0 and b[2] in (0x33, 0x55, 0xaa):
        return None
    require(frame['length'] == 8 and not any(frame[k] for k in ('fd', 'error', 'extended', 'rtr')),
            'Malformed independently captured compact frame')
    return dict(axis=b[0] & 15, ns=frame['received_steady'], code=int.from_bytes(b[1:3], 'big'),
                velocity=((b[3] << 4) | (b[4] >> 4))*100/4095-50,
                status=b[0] >> 4, mos=b[6], rotor=b[7], data_hex=b.hex())


def join_feedback(trace_lines, raw_rows):
    index = {}
    for frame in raw_rows:
        row = compact(frame)
        if row is not None:
            key = (row['axis'], row['ns'])
            require(key not in index, 'Duplicate independently captured compact timestamp')
            index[key] = row
    counts = {1: 0, 3: 0}
    previous = {1: 0, 3: 0}
    for line in trace_lines:
        fields = line.split()
        if fields[0] not in ('A', 'C'):
            continue
        require(len(fields) == 7, 'Unexpected source feedback trace schema')
        axis = 1 if fields[0] == 'A' else 3
        ns, code, status, mos, rotor = [int(fields[i]) for i in (1, 2, 4, 5, 6)]
        velocity = float(fields[3])
        require(ns > previous[axis], 'Source raw trace acquisition reordered')
        row = index.get((axis, ns))
        require(row is not None and (row['code'], row['velocity'], row['status'], row['mos'], row['rotor'])
                == (code, velocity, status, mos, rotor), 'Source trace has no exact independent CAN feedback')
        previous[axis] = ns
        counts[axis] += 1
    require(all(counts.values()), 'Both A/C independent raw joins required')
    return counts, index


def join_requests(commands, records, source):
    targets, neutral = {}, []
    for row in records:
        value = row['value']
        if row['kind'] == 'target':
            require(row['axis'] == 3 and value['client_id'] == source, 'Foreign or A/B target in pose capture')
            sequence = value['sequence']
            require(sequence not in targets, 'Duplicate recorded C target sequence')
            targets[sequence] = value
        elif row['kind'] == 'control' and value.get('operation') == 10:
            require(row['axis'] == 3 and value['client_id'] == source, 'Foreign source NEUTRAL')
            neutral.append(value)
    active = [r for r in commands if r['phase'] != 'neutral']
    require(len(targets) == len(active) and len(neutral) == 1, 'Incomplete independent source request capture')
    for command in active:
        row = targets.get(command['sequence'])
        require(row is not None and row['request_id'] == command['request_id']
                and row['valid_for'] == command['valid_for'] == .05
                and row['hold_until_lease_expiry'] is False and not row['token'], 'Source target identity differs')
        require(row['header']['stamp'] == dict(sec=command['stamp_sec'], nanosec=command['stamp_nanosec'])
                and all(row['target'][k] == command[k] for k in ('mode', 'position', 'velocity', 'kp', 'kd', 'torque')),
                'Independently received target differs from source log')
    rows = [c for c in commands if c['phase'] == 'neutral']
    require(len(rows) == 1, 'Exactly one final source NEUTRAL required')
    c, n = rows[0], neutral[0]
    require(n['request_id'] == c['request_id'] == 1 << 62 and n['kind'] == 2 and n['operation'] == c['operation'] == 10
            and n['valid_for'] == .05 and n['header']['stamp'] == dict(sec=c['stamp_sec'], nanosec=c['stamp_nanosec']),
            'Independent source NEUTRAL identity differs')
    return dict(targets=len(active), neutral=1)


def verify_notice(notice, commands, trace, summary):
    plans = [r for r in commands if r['phase'] == 'plan']
    times = [float(line.split()[1]) for line in trace if line.startswith('PUBLISH ')]
    require(len(plans) == len(times), 'Pose notification lacks complete request replay')
    first = next((i for i, row in enumerate(plans) if row['pose_phase'] == 1), None)
    require(first is not None, 'No committed source unload state')
    row = plans[first]
    expected = dict(type='POSE_UNLOAD', started=summary['started'], unload_start=times[first], endpoint=times[first]+1.,
        revision=row['pose_revision'], original_a=summary['pose_original_a'], original_c=summary['pose_original_c'],
        reference=row['position'], source=summary['source'], epoch=summary['static_guard_epoch'])
    require(notice == expected and notice['endpoint'] == summary['release_trigger'],
            'Live pose notice differs from exact committed source state')
    return expected


def disabled_tail(raw_rows, start, end):
    require(all(math.isfinite(v) for v in (start, end)) and end-start >= 2.-1e-9,
            'Whole original two-second disabled tail required')
    axes = {a: [] for a in (1, 2, 3)}
    for frame in raw_rows:
        row = compact(frame)
        if row:
            axes[row['axis']].append(row)
    result = {}
    for a, rows in axes.items():
        clocks = [r['ns']*1e-9 for r in rows]
        require(clocks and all(l < r for l, r in zip(clocks, clocks[1:])), 'Raw tail acquisition replay')
        first, last = bisect.bisect_right(clocks, start)-1, bisect.bisect_left(clocks, end)
        require(0 <= first < last < len(rows), 'Independent raw capture does not bracket the whole disabled tail')
        window = rows[first:last+1]
        require(all(r['status'] == 0 for r in window), 'Raw enabled/fault frame inside disabled tail')
        gap = max((r['ns']-l['ns'])*1e-9 for l, r in zip(window, window[1:]))
        require(gap < .020, 'Independent disabled tail has an interior raw gap')
        result[str(a)] = dict(samples=len(window), max_gap_s=gap, first_ns=window[0]['ns'], last_ns=window[-1]['ns'])
    return result


def verify(*, source_review, parent, monitor, recording, output):
    source = json.loads(checked(source_review).read_text())
    require(source.get('passed') is True and source['deterministic_state_and_request_match'] is True,
            'Exact source replay must pass before raw joins')
    trace = checked(source['trace']).read_text().splitlines()
    commands = [json.loads(x) for x in checked(source['commands']).read_text().splitlines()]
    summary = json.loads(checked(source['summary']).read_text())
    signed = verify_guards(commands)
    requests = join_requests(commands, [json.loads(x) for x in checked(recording).read_text().splitlines()], summary['source'])
    roles = {}
    for name, report_ref in (('parent', parent), ('monitor', monitor)):
        report = json.loads(checked(report_ref).read_text())
        proof = report['proof']; off = proof['off']; closure = report['closure']
        require(report['success'] is True and proof['failure'] is None and off['failure'] is None
                and proof['retirement']['success'] is True and not closure['errors'],
                'Complete normal parent and independent monitor lifecycle required')
        raw = {d: decode_capture(closure['raw'][d]['capture'], d.upper()) for d in ('rx', 'tx')}
        counts, index = join_feedback(trace, raw['rx'])
        for row in commands:
            if row['phase'] != 'neutral':
                guard = index.get((3, row['guard_frame_ns']))
                require(guard is not None and guard['data_hex'] == row['guard_frame_hex'], 'Signed guard lacks independent raw lineage')
        tail = disabled_tail(raw['rx'], off['tail_started'], off['tail_finished'])
        cp = proof['c']; zero = cp['first_raw_zero']; trigger = summary['release_trigger']
        binding = cp['release_binding']
        notice = verify_notice(binding['proposal'], commands, trace, summary)
        require(binding['failure'] is None and binding['event_time'] == trigger and binding['fallback'] is False,
                'Observer pose endpoint differs from the source')
        arrival = binding['verified']['arrival']; history = RawArrival({1: summary['pose_original_a'], 3: summary['pose_original_c']})
        for f in raw['rx']:
            if proof['armed'] <= f['received_steady']*1e-9 and f['host_ns']*1e-9 <= arrival['verified_at']:
                history.observe(dict(f, data=list(bytes.fromhex(f['data_hex']))), f['host_ns']*1e-9)
        require(history.verify(notice['unload_start'], summary['started'], arrival['verified_at']) == arrival,
                'Live arrival proof differs from its own independent raw capture')
        require(trigger <= zero <= trigger+.004 and cp['fd_wire'] <= trigger+.190,
                'Actual source zero/FD missed original deadlines')
        tx = raw['tx']
        require(any(f['can_id'] == 3 and bytes.fromhex(f['data_hex']) == ZERO and abs(f['received_steady']*1e-9-zero) < 1e-12 for f in tx),
                'Claimed first zero absent from independent TX')
        for f in tx:
            if f['can_id'] in (1, 2):
                require(bytes.fromhex(f['data_hex']) == FD, 'A/B native output or ENABLE during pose preparation')
        for frame in raw['rx']:
            row = compact(frame)
            if row and row['axis'] in (1, 2):
                require(row['status'] == 0, 'A/B raw enabled during pose preparation')
        native = native_output(raw, commands, summary['started'], zero)
        roles[name] = dict(report=report_ref, feedback_joins=counts, whole_disabled_tail=tail,
                           first_zero_latency_s=zero-trigger, native_output=native,
                           captures={d: closure['raw'][d]['capture'] for d in ('rx', 'tx')})
    review = dict(passed=True, source=reference(__file__), source_review=source_review, roles=roles,
                  recording=recording, signed_guard=signed, request_joins=requests,
                  restored_pose_verified=False, physical_preparation_qualified=False, hardware_admission=False)
    path = Path(output)
    with path.open('x') as stream:
        json.dump(review, stream, indent=2, allow_nan=False); stream.write('\n')
    return reference(path)
