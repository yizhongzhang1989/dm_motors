"""Strict offline source receipt verification. No hardware admission or IO.

The C ABI reader uses acquire loads for journal states. Verification uses the
frozen governor, independently observed ROS raw frames and setpoints. It does
not establish CAN transmission, monitor enforcement or physical response.
"""
import ctypes as C
import bisect
import csv
import hashlib
import json
import math
from pathlib import Path
import struct
import sys


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def require(ok, message):
    if not ok:
        raise ValueError(message)


class Library:
    def __init__(self, path, expected_sha):
        require(sha(path) == expected_sha, 'Verifier library binding')
        self.lib = C.CDLL(str(Path(path).resolve()))
        signatures = {
            'wp_error': (C.c_char_p, []),
            'wp_create': (C.c_void_p, [C.c_int, C.c_double, C.c_uint64, C.c_double]),
            'wp_destroy': (None, [C.c_void_p]),
            'wp_preview': (C.c_int, [C.c_void_p, C.c_int, C.c_double, C.c_uint64,
                                    C.c_uint64, C.POINTER(C.c_ubyte), C.POINTER(C.c_double)]),
            'wp_commit': (C.c_int, [C.c_void_p, C.c_int, C.c_double, C.c_uint64,
                                   C.c_uint64, C.POINTER(C.c_ubyte)]),
            'wp_bound': (C.c_double, [C.c_double] * 8),
            'wp_reader': (C.c_void_p, [C.c_char_p]),
            'wp_reader_destroy': (None, [C.c_void_p]),
            'wp_read': (C.c_int, [C.c_void_p, C.c_uint64, C.POINTER(C.c_ubyte)]),
        }
        for name, (restype, argtypes) in signatures.items():
            fn = getattr(self.lib, name)
            fn.restype, fn.argtypes = restype, argtypes

    def error(self):
        return self.lib.wp_error().decode()


FIELDS = ('state sequence index revision epoch frame_ns raw go preview_at alpha '
          'progress increment nominal_increment position velocity kp kd bound age '
          'planning_bound planning_age final_at final_bound publish_before publish_after').split()
PROPOSAL = ('revision index position_code velocity_code p_code alpha progress '
            'increment nominal_increment position velocity kp kd bound age '
            'planning_bound planning_age').split()
TARGET_FIELDS = ('position velocity kp kd torque').split()


def verify(journal, expected, library, library_sha, raw_observed, targets, commands, go):
    require(sys.byteorder == 'little' and struct.calcsize('<6Q8s18d') == 200,
            'Unsupported receipt ABI')
    journal = Path(journal)
    with journal.open('rb') as f:
        header_bytes = f.read(4096)
    header_line, padding = header_bytes.split(b'\n', 1)
    require(not any(padding), 'Journal header padding')
    header = json.loads(header_line)
    require(header == dict(schema=1, capacity=5251, stride=200, **expected),
            'Journal header binding')
    api = Library(library, library_sha)
    lib = api.lib
    raws = {}
    for r in raw_observed:
        require(r['ns'] not in raws or raws[r['ns']] == r['hex'], 'Conflicting observed raw')
        raws[r['ns']] = r['hex']
    observed = {}
    for t in targets:
        require(t['source'] == expected['source'], 'Foreign observed target')
        require(t['sequence'] not in observed, 'Duplicate observed target')
        observed[t['sequence']] = t
    logs = {}
    for r in commands:
        if r['message_type'] != 'MotorSetpoint':
            require(r['message_type'] == 'MotorRequest' and r['phase'] == 'neutral',
                    'Unexpected source command type')
            continue
        require(r['sequence'] not in logs, 'Duplicate command record')
        logs[r['sequence']] = r
    require(set(logs) == set(observed), 'Observed target/command coverage')
    for seq, t in observed.items():
        r = logs[seq]
        require(all(t[k] == r[k] for k in TARGET_FIELDS + ['source', 'request_id',
                    'valid_for', 'hold_until_lease_expiry', 'mode', 'stamp_sec', 'stamp_nanosec']),
                'Observed target differs from source record')
        require(t['request_id'] == seq and t['token'] == '' and t['valid_for'] == .05
                and t['hold_until_lease_expiry'] is False and t['mode'] == 1,
                'Setpoint envelope')
    wanted_sequences = {seq for seq, r in logs.items()
                        if r['phase'] == 'plan' and r['sample_elapsed'] >= 15.5}
    accepted = set()
    count = limited = 0
    maximum_age = maximum_bound = maximum_planning = maximum_publish = 0.
    final_progress = nominal_progress = 0.
    ended = False
    last_sequence = None
    reader = lib.wp_reader(str(journal).encode())
    require(reader, api.error())
    kernel = lib.wp_create(expected['anchor'], expected['clearance'], expected['epoch'], go)
    if not kernel:
        lib.wp_reader_destroy(reader)
        raise ValueError(api.error())
    try:
        for slot in range(5251):
            buf = (C.c_ubyte * 200)()
            status = lib.wp_read(reader, slot, buf)
            require(status >= 0, api.error())
            if status == 0:
                ended = True
                continue
            require(not ended, 'Receipt hole')
            require(status == 2, 'Uncommitted receipt is not an accepted target')
            r = dict(zip(FIELDS, struct.unpack('<6Q8s18d', bytes(buf))))
            require(all(math.isfinite(r[k]) for k in FIELDS[7:]), 'Nonfinite receipt')
            require(r['revision'] == slot and r['go'] == go and r['epoch'] == expected['epoch'],
                    'Receipt revision/start/epoch binding')
            seq = r['sequence']
            require(seq in wanted_sequences and seq not in accepted, 'Receipt target coverage')
            require(last_sequence is None or seq == last_sequence + 1, 'Receipt sequence ordering')
            require(raws.get(r['frame_ns']) == r['raw'].hex(), 'Receipt raw not independently observed')
            raw = (C.c_ubyte * 8).from_buffer_copy(r['raw'])
            out = (C.c_double * 17)()
            args = (kernel, r['index'], r['preview_at'], r['epoch'], r['frame_ns'], raw)
            require(lib.wp_preview(*args, out) == 0, api.error())
            proposal = dict(zip(PROPOSAL, out))
            for key in PROPOSAL:
                if key in r:
                    require(r[key] == proposal[key], 'Recomputed proposal mismatch: ' + key)
            t, log = observed[seq], logs[seq]
            require(all(t[k] == r[k] for k in ['position', 'velocity', 'kp', 'kd'])
                    and t['torque'] == 0., 'Receipt/observed target mismatch')
            # Exact operation order in src/dm_motor_control/src/protocol.cpp.
            codes = [int((t['position'] + 12.5) / 25 * 65535),
                     int((t['velocity'] + 50) / 100 * 4095),
                     int(t['kp'] / 500 * 4095), int(t['kd'] / 5 * 4095), 2047]
            require(codes == [int(proposal['position_code']), int(proposal['velocity_code']),
                              int(proposal['p_code']), 1638, 2047], 'Driver codec mismatch')
            require(r['preview_at'] <= r['final_at'] == r['publish_before'] <= r['publish_after']
                    and r['publish_before'] < go + 26., 'Publication chronology/endpoint')
            age = r['final_at'] - r['frame_ns'] * 1e-9
            require(0 <= age < .006, 'Final freshness boundary')
            data = r['raw']
            q = ((data[1] << 8) | data[2]) * 25. / 65535. - 12.5
            w = ((data[3] << 4) | (data[4] >> 4)) * 100. / 4095. - 50.
            bound = lib.wp_bound(r['position'], r['velocity'], r['kp'], r['kd'], 0., q, w, age)
            require(bound == r['final_bound'] and bound <= .70, 'Final original guard mismatch')
            require(log['guard_frame_ns'] == r['frame_ns'] and log['guard_frame_hex'] == r['raw'].hex()
                    and log['guard_bound'] == bound and log['monotonic_before'] == r['publish_before']
                    and log['monotonic_after'] == r['publish_after'], 'Source trace/receipt mismatch')
            require(lib.wp_commit(*args) == 0, api.error())
            accepted.add(seq)
            last_sequence = seq
            count += 1
            limited += r['alpha'] < 1.
            maximum_age = max(maximum_age, age)
            maximum_bound = max(maximum_bound, bound)
            maximum_planning = max(maximum_planning, r['planning_bound'])
            maximum_publish = max(maximum_publish, r['publish_after'] - r['publish_before'])
            final_progress = r['progress']
            nominal_progress += r['nominal_increment']
        require(accepted == wanted_sequences and count > 0, 'Missing governed receipts')
    finally:
        lib.wp_destroy(kernel)
        lib.wp_reader_destroy(reader)
    return dict(passed=True, receipts=count, limited=limited, progress=final_progress,
                unconsumed_nominal_progress=nominal_progress-final_progress,
                maximum_final_age=maximum_age, maximum_final_bound=maximum_bound,
                maximum_planning_bound=maximum_planning, maximum_publish_duration=maximum_publish,
                scope='Offline exact receipts plus independent ROS raw/setpoint observations; no CAN or plant proof')


def verify_case(case_dir, library, library_sha, kernel_sha, source_sha):
    case_dir = Path(case_dir)
    def read(name):
        return json.loads((case_dir / name).read_text())
    spawn, result = read('SPAWN.json'), read('RESULT.json')
    starts = [e['started'] for e in result['events'] if e['type'] == 'START']
    require(len(starts) == 1, 'Independent START event missing/ambiguous')
    go = starts[0]
    sends = [int(e['line'].split()[1]) for e in result['sent'] if e['line'].startswith('GO_AT ')]
    require(len(sends) == 1 and sends[0] * 1e-9 == go, 'Independent scheduled GO mismatch')
    expected = dict(source=spawn['client'], epoch=spawn['epoch'], anchor=spawn['anchor'],
                    clearance=spawn['clearance'], plan_sha256=spawn['plan']['sha256'],
                    kernel_sha256=kernel_sha, source_sha256=source_sha)
    commands = [json.loads(s) for s in (case_dir / 'commands.jsonl').read_text().splitlines()]
    plan_path = Path(spawn['plan']['path'])
    require(sha(plan_path) == spawn['plan']['sha256'], 'Static plan binding changed')
    with plan_path.open() as f:
        plan = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    times = [r['time'] for r in plan]
    static_count = 0
    for r in commands:
        if r['message_type'] != 'MotorSetpoint':
            continue
        if r['phase'] in ['probe', 'arming']:
            wanted = plan[0]
        elif r['phase'] == 'plan' and r['sample_elapsed'] < 15.5:
            wanted = plan[bisect.bisect_right(times, r['sample_elapsed'])-1]
        else:
            continue
        require(all(r[k] == wanted[k] for k in TARGET_FIELDS), 'Static prefix target changed')
        static_count += 1
    controls = read('CONTROLS-OBSERVED.json')
    require(len(controls) == 1 and controls[0]['source'] == spawn['client']
            and controls[0]['operation'] == 10
            and controls[0]['request_id'] == 4611686018427387904,
            'Source NEUTRAL identity/count; unexpected control operation')
    answer = verify(case_dir / 'receipts.bin', expected, library, library_sha,
                    read('RAW-OBSERVED.json'), read('TARGETS-OBSERVED.json'), commands, go)
    answer.update(static_prefix_targets=static_count, neutral_identity_verified=True)
    return answer
