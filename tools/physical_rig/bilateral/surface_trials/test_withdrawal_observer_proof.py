"""Boundary replay of real source receipts with explicitly simulated observers.

No ROS, motors or actual timing qualification. Source history remains exact.
"""
import copy
import json
import mmap
from pathlib import Path
import struct
import sys
import tempfile

from withdrawal_live_proof import WithdrawalLiveProof
from withdrawal_observer_proof import WithdrawalObserverProof
from withdrawal_receipt_verifier import FIELDS


def load_parent(directory):
    root = Path(directory)
    config = json.loads((root / 'PARENT-CONFIG.json').read_text())['withdrawal_proof']
    original = (root / 'withdrawal-receipts.bin').read_bytes()
    rows = [dict(zip(FIELDS, struct.unpack_from('<6Q8s18d', original, i)))
            for i in range(4096, len(original), 200)]
    rows = [r for r in rows if r['state'] == 2]
    targets = []
    for line in (root / 'data/targets.jsonl').read_text().splitlines():
        r = json.loads(line)
        if r['axis'] == 3 and r['client_id'] == config['expected']['source']:
            targets.append(dict(r['target'], source=r['client_id'], sequence=r['sequence'],
                request_id=r['request_id'], token=r['token'], valid_for=r['valid_for'],
                hold_until_lease_expiry=r['hold_until_lease_expiry'], observed=r['host_time']))
    assert rows and len(targets) >= rows[-1]['sequence']
    return dict(config=config, original=original, rows=rows, targets=targets, go=rows[0]['go'])


def replay(data, mutation=None, seconds=.008, legacy=False):
    rows = copy.deepcopy(data['rows'])
    # Last row permits late evidence without a later target obscuring the
    # intended boundary with a sequence-gap rejection.
    victim = rows[-1]
    if mutation == 'stale_final':
        victim['final_at'] = victim['publish_before'] = victim['frame_ns']*1e-9+.006001
        victim['publish_after'] = victim['publish_before']+.00001
    if mutation == 'stale_preview':
        victim['preview_at'] = victim['frame_ns']*1e-9+.006001
    byseq = {r['sequence']: r for r in rows}
    rawmap = {r['frame_ns']: r['raw'] for r in rows}
    events = [(ns*1e-9+.0001, 'raw', (ns, b)) for ns, b in rawmap.items()]
    for source in data['targets']:
        t = dict(source)
        r = byseq.get(t['sequence'])
        if r:
            at = max(r['publish_after'], r['preview_at'])+.0018
            if r is victim and mutation in ('late_target', 'parent_only'):
                at = r['preview_at']+(.008001 if mutation == 'late_target' else .012)
            if r is victim and mutation == 'edge_inside':
                at = r['preview_at']+seconds-.000001
            published = r['publish_before']
        else:
            at = min(t['observed'], data['go']+15.499)
            published = at-.00001
        t.update(publication_lower=published, publication_upper=published)
        if not (mutation == 'missing_target' and r is victim):
            events.append((at, 'target', t))
    for r in rows:
        if mutation == 'missing_receipt' and r is victim:
            continue
        events.append((r['preview_at'], 'propose', r))
        if not (mutation == 'uncommitted' and r is victim):
            events.append((max(r['publish_after'], r['preview_at']), 'commit', r))
    first = min(e[0] for e in events)
    end = max(e[0] for e in events)+.03
    events += [(first+i*.0005, 'tick', None) for i in range(int((end-first)/.0005)+1)]
    events.sort(key=lambda e: e[0])
    clock = [first]
    config = data['config']
    with tempfile.TemporaryDirectory(prefix='withdrawal-observer-boundary-') as tmp:
        path = Path(tmp)/'journal.bin'
        path.write_bytes(data['original'][:4096]+bytes(len(data['original'])-4096))
        cls = WithdrawalLiveProof if legacy else WithdrawalObserverProof
        kwargs = dict(read_clock=lambda: clock[0])
        if not legacy:
            kwargs['evidence_seconds'] = seconds
        p = cls(path, config['expected'], config['library']['path'],
                config['library']['sha256'], data['go'], **kwargs)
        if mutation == 'late_completion':
            original_commit = p.lib.wp_commit
            def commit(*args):
                result = original_commit(*args)
                if p.count == victim['revision']:
                    clock[0] = victim['preview_at']+seconds+.000001
                return result
            p.lib.wp_commit = commit
        if mutation == 'late_acquire':
            original_read = p._read
            def read(slot):
                result = original_read(slot)
                if slot == victim['revision'] and victim['sequence'] in p.targets:
                    clock[0] = victim['preview_at']+seconds+.000001
                return result
            p._read = read
        error = None
        with path.open('r+b') as f, mmap.mmap(f.fileno(), 0) as writer:
            try:
                for now, kind, value in events:
                    clock[0] = now
                    if kind == 'raw':
                        if mutation == 'missing_raw' and value[0] == victim['frame_ns']:
                            continue
                        p.raw(*value, now, config['expected']['epoch'])
                    elif kind == 'target':
                        if mutation == 'forged_target' and value['sequence'] == victim['sequence']:
                            value['velocity'] += .01
                        p.target(value, now)
                    elif kind in ('propose', 'commit'):
                        r = dict(value)
                        r['state'] = 1 if kind == 'propose' else 2
                        if kind == 'propose':
                            for k in FIELDS[21:]:
                                r[k] = 0.
                        elif mutation == 'changed_prefix' and value is victim:
                            r['velocity'] += .01
                        start = 4096+r['revision']*200
                        writer[start:start+200] = struct.pack('<6Q8s18d', *(r[k] for k in FIELDS))
                    p.poll(now)
                clock[0] = end
                p.finish(end)
                assert p.count == len(rows)
            except Exception as exc:
                error = str(exc)
            finally:
                report = p.report()
                if error is not None:
                    try:
                        p.poll(end)
                        raise AssertionError('Failure was not sticky')
                    except ValueError as exc:
                        assert str(exc) == error
                p.close()
    return dict(mutation=mutation, seconds=seconds, legacy=legacy,
                passed=error is None, error=error, report=report)


def failure_latch():
    from withdrawal_c26_adapter import derive
    class Base:
        def __init__(self):
            self.sources = {3: 'test'}
            self.bus_epoch = 1
            self.evidence_role = 'independent_monitor'
            self.failure = None
        def fail(self, reason):
            self.failure = self.failure or reason
    cls = derive(Base, lambda row: True, lambda row: row['interval'], lambda role: .008)
    p = cls(withdrawal_config=dict(expected=dict(source='test', epoch=1)))
    calls = []
    def rejected(*args):
        calls.append(args)
        raise ValueError('injected active evidence failure')
    p.withdrawal.target = rejected
    assert p.target_membership({}, 1.) == 'rejected'
    assert p.failure == 'Withdrawal exact evidence: injected active evidence failure'
    assert p.target_membership({}, 2.) == 'rejected' and len(calls) == 1
    assert p.withdrawal_evidence('raw', None) == 'rejected'
    assert len(calls) == 1
    return dict(passed=True, failure=p.failure,
                scope='Active evidence rejection remains latched; independent STOP proof remains external')


def run(directory):
    data = load_parent(directory)
    good = [replay(data), replay(data, 'edge_inside'), replay(data, 'parent_only', .020)]
    cases = [(None, True, '6ms raw validity'),
             ('parent_only', False, 'observer deadline exceeded'),
             ('late_target', False, 'observer deadline exceeded'),
             ('late_acquire', False, 'observer deadline exceeded'),
             ('late_completion', False, 'verification completed after observer deadline'),
             ('stale_final', False, 'Live final guard freshness'),
             ('stale_preview', False, 'Live preview guard freshness'),
             ('missing_raw', False, 'observer deadline exceeded'),
             ('missing_target', False, 'observer deadline exceeded'),
             ('missing_receipt', False, 'Target lacks withdrawal receipt'),
             ('uncommitted', False, 'observer deadline exceeded'),
             ('forged_target', False, 'Receipt/target observation mismatch'),
             ('changed_prefix', False, 'Proposed receipt prefix changed')]
    bad = [replay(data, mutation, legacy=old) for mutation, old, reason in cases]
    passed = all(r['passed'] for r in good) and all(not r['passed'] and reason in r['error']
               for r, (_, _, reason) in zip(bad, cases))
    latch = failure_latch()
    return dict(passed=passed and latch['passed'], cases=len(good)+len(bad)+1,
                failure_latch=latch, results=good+bad,
                actual_source_records=len(data['rows']),
                scope='Exact real source history; simulated independent observation times; no runtime qualification')


if __name__ == '__main__':
    result = run(sys.argv[1])
    Path(sys.argv[2]).write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k != 'results'}))
    print([(r['mutation'], r['legacy'], r['error']) for r in result['results']])
    sys.exit(0 if result['passed'] else 1)
