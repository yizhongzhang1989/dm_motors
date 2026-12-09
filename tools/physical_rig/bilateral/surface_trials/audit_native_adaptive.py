#!/usr/bin/env python3
"""Reconcile private adaptive decision, native feedback and transmitted codes.

This validates recorded protocol execution, not mechanics or hardware admission.
Every policy history sample and the task start are not explicitly traced, so this
is not a complete independent replay of the adaptive policy.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path


def audit(directory):
    result = json.loads((directory / 'RESULT.json').read_text())
    assert result['completed'] and result['all_owned_exited']
    records = [json.loads(line) for line in (directory / 'records.jsonl').open()]
    values = lambda kind: [r['value'] for r in records if r['kind'] == kind]
    decisions = values('adaptive_decision')
    emitted = [r for r in values('driver_tx') if r['source'] == 'mit_adaptive425']
    completions = [r for r in values('tx_completed')
                   if r['context']['source_id'] == 'mit_adaptive425']
    assert decisions and len(decisions) == len(emitted) == len(completions)
    assert [r[0] for r in decisions] == list(range(len(decisions)))
    assert [r['source_sequence'] for r in emitted] == list(range(1, len(emitted)+1))
    assert [r['context']['source_sequence'] for r in completions] == list(range(1, len(completions)+1))
    native = {(r['axis'], r['ns']): r for r in values('raw_rx')}
    wire = {(r['id'], r['ns'], r['data']) for r in values('wire')}
    stopped = result['checks']['local_STOP_ns']
    assert (3, stopped, 'fffffffffffffffd') in wire
    stop_completions = [r for r in values('tx_completed')
                        if r['frame']['can_id'] == 3 and r['frame']['received_steady'] == stopped]
    assert len(stop_completions) == 1 and stop_completions[0]['origin'] == 0
    for d, tx, done in zip(decisions, emitted, completions):
        assert len(d) == 12 and all(math.isfinite(v) for v in d)
        for axis, offset in ((1, 2), (3, 5)):
            acquired, position, velocity = d[offset:offset+3]
            assert 0 <= d[1]-acquired <= .004
            ns = round(acquired*1e9)
            matches = [native[(axis, n)] for n in range(ns-1, ns+2) if (axis, n) in native]
            assert len(matches) == 1, 'Decision native acquisition not in raw RX'
            sample = matches[0]
            assert sample['status'] == 1
            b = bytes.fromhex(sample['data'])
            p = ((b[1] << 8) | b[2])*25/65535-12.5
            v = ((b[3] << 4) | (b[4] >> 4))*100/4095-50
            assert abs(position-p) < 1e-12 and abs(velocity-v) < 1e-12
        kd, ff = int(d[10]), int(d[11])
        assert 164 <= kd <= 491 and 0 <= d[9] <= .65
        baseline = math.floor(2047.5+2.5*kd*5/4095+.5)
        assert ff == baseline-math.floor(d[9]*4095/20+.5)
        b = bytes.fromhex(tx['data'])
        assert ((b[5] << 4) | (b[6] >> 4), ((b[6] & 15) << 8) | b[7]) == (kd, ff)
        assert done['request_sequence'] == tx['bus_sequence']
        assert done['origin'] == 0 and done['context']['publisher_id'] == 'driver-native-adaptive'
        assert bytes(done['frame']['data']) == b
        sent = done['frame']['received_steady']
        assert (3, sent, b.hex()) in wire and sent < stopped
        assert done['send_completed_steady'] <= done['context']['valid_until_steady']
    assert all(data == 'fffffffffffffffd' for axis, ns, data in wire if axis == 3 and ns >= stopped)
    times = [r['frame']['received_steady'] for r in completions]
    return dict(case=directory.name, decisions=len(decisions), raw_feedback_matches=2*len(decisions),
                transmitted_code_matches=len(completions),
                maximum_wire_gap_ms=max((b-a)/1e6 for a,b in zip(times,times[1:])),
                local_STOP_ns=stopped, no_C_target_after_STOP=True,
                records=dict(path=str(directory/'records.jsonl'),
                             sha256=hashlib.sha256((directory/'records.jsonl').read_bytes()).hexdigest()),
                scope='Recorded private protocol execution only; no full policy replay or physical admission.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories', nargs='+', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    results = [audit(p) for p in args.directories]
    with args.output.open('x') as stream:
        json.dump(dict(passed=True, cases=results, hardware_admission=False), stream, indent=2)
        stream.write('\n')
    print(json.dumps(dict(passed=True, cases=len(results), decisions=sum(r['decisions'] for r in results))))
