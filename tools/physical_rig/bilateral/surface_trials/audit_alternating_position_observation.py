"""Join private typed observations to independent CAN TX/RX records.

Usage: python3 audit_alternating_position_observation.py CASE_DIRECTORY OUTPUT
This audits instrumentation only; simulated encoder values do not establish
physical independence, sensor accuracy, or a usable force-control system.
"""
import collections
import hashlib
import json
from pathlib import Path
import struct
import sys


def reference(path):
    return dict(path=str(path.resolve()), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def audit(case):
    case = Path(case)
    coupled = case / 'coupled'
    samples_file = coupled / 'PAIRED-OBSERVATIONS001.json'
    rows_file = coupled / 'workers/monitor.jsonl'
    samples = json.loads(samples_file.read_text())['samples']
    rows = [json.loads(line) for line in rows_file.read_text().splitlines()]
    plan = json.loads((coupled / 'workers/PLAN.json').read_text())
    result = json.loads((case / 'RESULT.json').read_text())
    assert result['completed'] and result['all_owned_exited']
    replies = [r for r in rows if r['kind'] in ('motor_register_reply', 'output_register_reply')]
    transmissions = [r for r in rows if r['kind'] == 'tx' and r['id'] == 2047
                     and bytes.fromhex(r['data'])[:4] in
                     (bytes([axis, 0, 51, rid]) for axis in (1, 3) for rid in (80, 81))]
    used_tx, used_rx, ids = set(), set(), set()
    groups = collections.defaultdict(list)
    counts = collections.Counter()
    failed = []
    max_rtt = 0
    for s in samples:
        axis, rid = s['axis'], s['rid']
        assert axis in (1, 3) and rid in (80, 81)
        assert s['bus_epoch'] == plan['epoch'] and s['epoch'] > 0
        assert not s['device_sample_time_known']
        key = (axis, s['id'])
        assert key not in ids
        ids.add(key)
        assert s['id'] > 0 and s['requested'] > 0
        data = bytes([axis, 0, 51, rid, 0, 0, 0, 0]).hex()
        if not s['valid']:
            assert s['state'] in (2, 3, 4)
            if s['locked']:
                assert not any(t['requested'] > s['completed'] for t in samples if t['axis'] == axis)
                assert not any(t['ns'] > s['completed'] for t in transmissions
                               if bytes.fromhex(t['data'])[0] == axis)
            if s['state'] == 2:
                assert s['locked'] and s['completed'] - s['requested'] >= 20_000_000
                if not s['tx']:
                    assert not any(t['data'] == data and s['requested'] <= t['started']
                                   < s['completed'] for t in transmissions)
            failed.append(s)
            continue
        assert s['state'] == 1 and not s['locked']
        assert s['requested'] <= s['tx'] < s['rx'] <= s['completed']
        assert s['rx'] - s['requested'] < 20_000_000
        # The driver's observed TX timestamp is inside the independently
        # recorded send interval; it need not equal send_completed_steady.
        tx = [t for t in transmissions if t['data'] == data
              and t['started'] <= s['tx'] <= t['ns'] < s['rx']]
        rx = [r for r in replies if r['axis'] == axis and r['ns'] == s['rx']
              and bytes.fromhex(r['data'])[:4] == bytes([axis, 0, 51, rid])]
        assert len(tx) == len(rx) == 1
        t, r = tx[0], rx[0]
        assert s['requested'] <= t['submitted'] <= t['started']
        assert t['origin'] == 0
        assert t['token'] == plan['tokens'][plan['namespace'] + f'/motor_{axis}/motor_controller']
        for envelope in (t['envelope'], r['envelope']):
            assert envelope['length'] == 8 and not envelope['channel']
            assert not any(envelope[k] for k in ('fd', 'brs', 'extended', 'rtr', 'error'))
        assert r['envelope']['id'] == 0
        assert t['dispatch'] not in used_tx and (axis, r['ns']) not in used_rx
        used_tx.add(t['dispatch'])
        used_rx.add((axis, r['ns']))
        assert s['raw'] == r['raw_word'] == struct.unpack('<I', bytes.fromhex(r['data'])[4:])[0]
        assert s['value'] == r['value'] == struct.unpack('<f', bytes.fromhex(r['data'])[4:])[0]
        assert 0 < r['ns'] - t['ns'] < 4_000_000
        max_rtt = max(max_rtt, r['ns'] - t['ns'])
        groups[(axis, s['epoch'], s['source'], s['task'])].append(s)
        counts[(axis, rid)] += 1
    for axis in (1, 3):
        assert all(counts[(axis, rid)] >= 10 for rid in (80, 81))
    group_results = []
    for key, group in groups.items():
        group.sort(key=lambda s: s['id'])
        if {s['rid'] for s in group} == {80, 81}:
            assert group[0]['rid'] == 80 and group[0]['id'] == 1
            for a, b in zip(group, group[1:]):
                assert b['requested'] > a['requested'] and b['tx'] > a['rx']
                if b['id'] == a['id'] + 1:
                    assert a['rid'] != b['rid']
            duration = group[-1]['requested'] - group[0]['requested']
            assert len(group) <= duration // 8_000_000 + 2
        group_results.append(dict(identity=key, samples=len(group),
                                  sensors=sorted({s['rid'] for s in group})))
    return dict(passed=True, scope='Private observation transport and attribution only',
                inputs=[reference(samples_file), reference(rows_file)],
                valid_samples=len(used_rx), tx_requests=len(transmissions),
                raw_replies=len(replies), unmatched_tx=len(transmissions) - len(used_tx),
                unmatched_rx=len(replies) - len(used_rx),
                counts={f'{axis}:{rid}': n for (axis, rid), n in counts.items()},
                max_roundtrip_ms=max_rtt / 1e6, groups=group_results,
                invalid_observations=failed, hardware_qualified=False)


if __name__ == '__main__':
    report = audit(sys.argv[1])
    report['auditor'] = reference(Path(__file__))
    with Path(sys.argv[2]).open('x') as stream:
        json.dump(report, stream, indent=2)
        stream.write('\n')
    print(json.dumps({k: report[k] for k in ('passed', 'valid_samples', 'counts', 'max_roundtrip_ms')}))
