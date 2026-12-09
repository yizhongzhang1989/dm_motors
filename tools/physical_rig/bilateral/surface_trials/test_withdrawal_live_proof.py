"""Deterministic event replay and fault injection for the incremental proof.

Journal visibility and wire events here are simulated, using frozen source
records. The separate live ROS harness is required for runtime qualification.
"""
import copy
import json
import math
import mmap
from pathlib import Path
import struct
import sys
import tempfile

from withdrawal_live_proof import WithdrawalLiveProof
from withdrawal_receipt_verifier import FIELDS, sha


def load(case_dir, library, source_cpp):
    case_dir = Path(case_dir)
    def read(name):
        return json.loads((case_dir / name).read_text())
    spawn, result = read('SPAWN.json'), read('RESULT.json')
    go = next(e['started'] for e in result['events'] if e['type'] == 'START')
    expected = dict(source=spawn['client'], epoch=spawn['epoch'], anchor=spawn['anchor'],
                    clearance=spawn['clearance'], plan_sha256=spawn['plan']['sha256'],
                    kernel_sha256=sha(Path(__file__).with_name('withdrawal_progress_governor.hpp')),
                    source_sha256=sha(source_cpp))
    original = (case_dir / 'receipts.bin').read_bytes()
    rows = [dict(zip(FIELDS, struct.unpack('<6Q8s18d', original[i:i+200])))
            for i in range(4096, len(original), 200)]
    rows = [r for r in rows if r['state'] == 2]
    return dict(expected=expected, go=go, original=original, rows=rows,
                raw=read('RAW-OBSERVED.json'), targets=read('TARGETS-OBSERVED.json'),
                library=str(library), library_sha=sha(library))


def replay(data, mutation=None):
    original, rows, go = data['original'], data['rows'], data['go']
    victim = rows[5]
    events = []
    for r in data['raw']:
        if mutation == 'missing_raw' and r['ns'] == victim['frame_ns']:
            continue
        events.append((r['observed'], 'raw', dict(r)))
    for t in data['targets']:
        if mutation == 'missing_target' and t['sequence'] == victim['sequence']:
            continue
        events.append((t['at'], 'target', dict(t)))
    raw_at = {r['ns']: r['observed'] for r in data['raw']}
    target_at = {r['sequence']: r['at'] for r in data['targets']}
    for r in rows:
        if mutation == 'missing_receipt' and r['revision'] == 5:
            continue
        events.append((r['preview_at'], 'propose', dict(r)))
        if not (mutation == 'orphan' and r['revision'] == 5):
            events.append((r['publish_after'], 'commit', dict(r)))
        if r['revision'] % 100 == 10:
            acquired = max(raw_at[r['frame_ns']], target_at[r['sequence']], r['publish_after']) + .0001
            if acquired < go + 25.9:
                events.append((acquired+.0001, 'wire', (int(acquired*1e9), dict(r))))
    if mutation == 'late_wire':
        events.append((go+26.001, 'wire', (int((go+26.0005)*1e9), dict(rows[-1]))))
    first, end = min(e[0] for e in events), max(e[0] for e in events)+.008
    events += [(first+i*.001, 'tick', None) for i in range(int((end-first)/.001)+1)]
    events.sort(key=lambda e: e[0])
    with tempfile.TemporaryDirectory(prefix='withdrawal-live-test-') as tmp:
        path = Path(tmp) / 'journal.bin'
        path.write_bytes(original[:4096] + b'\0' * (len(original)-4096))
        with path.open('r+b') as f, mmap.mmap(f.fileno(), 0) as writer:
            observed_clock = [first]
            proof = WithdrawalLiveProof(path, data['expected'], data['library'], data['library_sha'], go,
                                        read_clock=lambda: observed_clock[0])
            error = None
            changed = False
            try:
                for now, kind, value in events:
                    observed_clock[0] = now
                    if kind == 'raw':
                        payload = bytes.fromhex(value['hex'])
                        epoch = data['expected']['epoch']
                        if value['ns'] == victim['frame_ns']:
                            if mutation == 'wrong_raw':
                                payload = payload[:2]+bytes([payload[2]^1])+payload[3:]
                            if mutation == 'wrong_epoch':
                                epoch += 1
                        proof.raw(value['ns'], payload, now, epoch)
                    elif kind == 'target':
                        if value['sequence'] == victim['sequence']:
                            if mutation == 'forged_target':
                                value['position'] += 25/65535
                            elif mutation == 'malformed_target':
                                del value['velocity']
                        proof.target(value, now)
                    elif kind in ('propose', 'commit'):
                        slot = value['revision']
                        if slot == 5:
                            if mutation == 'wrong_revision':
                                value['revision'] += 1
                            elif mutation == 'future_receipt':
                                value['preview_at'] += .01
                            elif mutation == 'changed_prefix' and kind == 'commit':
                                value['velocity'] += .001
                        value['state'] = 1 if kind == 'propose' else 2
                        if kind == 'propose':
                            for key in FIELDS[21:]:
                                value[key] = 0.
                        writer[4096+slot*200:4296+slot*200] = struct.pack('<6Q8s18d', *(value[k] for k in FIELDS))
                    elif kind == 'wire':
                        ns, r = value
                        codes = [int((r['position']+12.5)/25*65535),
                                 int((r['velocity']+50)/100*4095), int(r['kp']/500*4095), 1638, 2047]
                        if mutation == 'wrong_wire' and not changed:
                            codes[0] += 1000
                            changed = True
                        proof.wire(ns, codes, now)
                    if mutation == 'poll_starved' and victim['preview_at'] <= now < victim['preview_at']+.008:
                        continue
                    if mutation == 'batched_callbacks' and go+15.5 <= now < go+15.502:
                        continue
                    if mutation == 'read_overlap' and kind == 'propose' and value['revision'] == 0:
                        proof.poll(max(proof.clock, now-1e-7))
                        continue
                    proof.poll(now)
                observed_clock[0] = end
                result = proof.finish(end)
                if result['receipts'] != len(rows):
                    raise ValueError('Replay receipt coverage')
            except ValueError as exc:
                error = str(exc)
                count = proof.count
                try:
                    proof.poll(max(proof.clock, end))
                    sticky = False
                except ValueError as repeated:
                    sticky = str(repeated) == error and proof.count == count
                result = proof.report()
                result['sticky_failure'] = sticky
            finally:
                proof.close()
    return dict(mutation=mutation, accepted=error is None, error=error, result=result)


def run(normal, constrained, library, source_cpp):
    data = load(normal, library, source_cpp)
    rows = [replay(data), replay(load(constrained, library, source_cpp)),
            replay(data, 'batched_callbacks'), replay(data, 'read_overlap')]
    expected = {
        'missing_receipt': 'Target lacks withdrawal receipt',
        'missing_raw': 'Independent receipt join exceeded6ms',
        'wrong_raw': 'Receipt/raw observation mismatch',
        'forged_target': 'Receipt/target observation mismatch',
        'missing_target': 'Source target sequence gap/replay',
        'orphan': 'Independent receipt join exceeded6ms',
        'changed_prefix': 'Proposed receipt prefix changed',
        'future_receipt': 'Future receipt preview',
        'wrong_revision': 'Live receipt binding/revision',
        'poll_starved': 'Independent receipt join exceeded6ms',
        'wrong_epoch': 'Independent raw epoch changed',
        'malformed_target': 'velocity',
        'wrong_wire': 'Wire lacks an exact validated live target',
        'late_wire': 'Wire clock/endpoint boundary',
    }
    for mutation in expected:
        row = replay(data, mutation)
        row['expected_rejection'] = expected[mutation]
        rows.append(row)
    passed = all(r['accepted'] for r in rows[:4]) and all(
        not r['accepted'] and r['expected_rejection'] in r['error']
        and r['result']['sticky_failure'] for r in rows[4:])
    return dict(passed=passed, cases=len(rows), rows=rows,
                scope='Event replay with simulated journal visibility and synthetic wire; no live process or actual CAN proof')


if __name__ == '__main__':
    result = run(*sys.argv[1:])
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result['passed'] else 1)
