"""Deterministic callback-order tests using real source records, simulated TX.

No ROS, driver or hardware is started; this does not qualify actual TX timing.
"""
import copy
import json
import mmap
from pathlib import Path
import struct
import sys
import tempfile

from test_withdrawal_live_proof import load
from withdrawal_receipt_verifier import FIELDS
from withdrawal_supervision_bridge import WithdrawalSupervisionBridge, codes


def replay(data, mutation=None, proof_class=WithdrawalSupervisionBridge):
    go, rows = data['go'], data['rows']
    victim = rows[5]
    byseq = {r['sequence']: r for r in rows}
    firstseq = rows[0]['sequence']
    exact_prefix = {tuple(t[k] for k in ('position', 'velocity', 'kp', 'kd', 'torque', 'mode'))
                    for t in data['targets'] if t['sequence'] < firstseq}
    def static(t):
        return tuple(t[k] for k in ('position', 'velocity', 'kp', 'kd', 'torque', 'mode')) in exact_prefix
    events = [(r['observed'], 'raw', dict(r)) for r in data['raw']]
    for t in data['targets']:
        t = dict(t)
        r = byseq.get(t['sequence'])
        published = r['publish_before'] if r else min(t['at']-.00001, go+15.5-.000001)
        at = t['at']
        if mutation == 'tx_before_target' and r:
            at = max(at, r['publish_after']+.0008)
        if mutation == 'late_prefix_callback' and t['sequence'] == firstseq-1:
            at = go+15.5001
        if mutation == 'forged_target' and t['sequence'] == victim['sequence']:
            t['velocity'] += .01
        nested = dict(client_id=t.pop('source'), sequence=t['sequence'], request_id=t['request_id'],
            token=t['token'], valid_for=t['valid_for'], hold_until_lease_expiry=False,
            target={k:t[k] for k in ('position','velocity','kp','kd','torque','mode')},
            interval=dict(lower=published, upper=published))
        events.append((at, 'target', nested))
    for r in rows:
        if not (mutation == 'missing_receipt' and r['revision'] == 5):
            events.append((r['preview_at'], 'propose', dict(r)))
            events.append((r['publish_after'], 'commit', dict(r)))
        if r['revision'] % 5 == 0:
            stamp = r['publish_after']+.00005
            native = codes(dict(r, torque=0.))
            events.append((stamp+.00001, 'wire', (int(stamp*1e9), native)))
    prefix = next(t for t in data['targets'] if t['sequence'] == firstseq-1)
    if mutation in ('handoff_prefix', 'expired_prefix'):
        # At15.56 the quantized dynamic target can legitimately have the same
        # tuple as the final prefix. Use17s, when its P code has changed, so the
        # negative case really has no current exact matching candidate.
        stamp = go+(15.5003 if mutation == 'handoff_prefix' else 17.)
        events.append((stamp+.00001, 'wire', (int(stamp*1e9), codes(prefix))))
    if mutation in ('unobserved_static', 'wire_overflow', 'late_wire', 'wrong_wire'):
        stamp = go+(26.0001 if mutation == 'late_wire' else 15.6)
        native = codes(prefix) if mutation == 'late_wire' else (100,2047,123,1638,2047)
        for i in range(33 if mutation == 'wire_overflow' else 1):
            events.append((stamp+(i+1)*1e-6, 'wire', (int((stamp+i*1e-6)*1e9), native)))
    events.append((go-.0002, 'bind', None))
    first = min(e[0] for e in events)
    end = max(e[0] for e in events)+.03
    events += [(first+i*.0005,'tick',None) for i in range(int((end-first)/.0005)+1)]
    events.sort(key=lambda e:e[0])
    original=data['original']
    with tempfile.TemporaryDirectory(prefix='withdrawal-bridge-test-') as tmp:
        path=Path(tmp)/'journal.bin'
        path.write_bytes(original[:4096]+b'\0'*(len(original)-4096))
        clock=[first]
        config=dict(journal=str(path),expected=data['expected'],
                    library=dict(path=data['library'],sha256=data['library_sha']))
        bridge=proof_class(config,static,lambda row:row['interval'],
                    evidence_seconds=.008,read_clock=lambda:clock[0])
        error=None
        accepted=[]
        with path.open('r+b') as f,mmap.mmap(f.fileno(),0) as writer:
            try:
                for now,kind,value in events:
                    clock[0]=now
                    if kind=='bind':bridge.bind(go,now)
                    elif kind=='raw':
                        if mutation=='missing_raw' and value['ns']==victim['frame_ns']:continue
                        bridge.raw(value['ns'],bytes.fromhex(value['hex']),now,data['expected']['epoch'])
                    elif kind=='target':bridge.target(value,now)
                    elif kind=='wire':bridge.wire(value[0],value[1],now)
                    elif kind in ('propose','commit'):
                        value['state']=1 if kind=='propose' else 2
                        if kind=='propose':
                            for k in FIELDS[21:]:value[k]=0.
                        slot=value['revision']
                        writer[4096+slot*200:4296+slot*200]=struct.pack('<6Q8s18d',*(value[k]for k in FIELDS))
                    if mutation=='late_supervisor_tick' and go+15.4995 <= now < go+15.5065:
                        continue
                    accepted.extend(bridge.poll(now))
                clock[0]=end
                report=bridge.finish(end)
                # Dependencies can now complete verification inside raw/target
                # callbacks, before the next explicit poll returns any rows.
                assert report['live']['receipts']==len(rows)
                assert report['pending_wires']==0
            except Exception as exc:
                error=str(exc)
                report=bridge.report()
                try:
                    clock[0]=end
                    bridge.poll(end)
                    sticky=False
                except ValueError as again:sticky=str(again)==error
                report['sticky_failure']=sticky
            finally:bridge.close()
    return dict(mutation=mutation,passed=error is None,error=error,report=report)


def run(normal,constrained,library,source):
    data=load(normal,library,source)
    results=[replay(data),replay(load(constrained,library,source))]
    results += [replay(data,k)for k in ('tx_before_target','handoff_prefix','late_prefix_callback')]
    reasons={
        'missing_receipt':'Target lacks withdrawal receipt',
        'missing_raw':'Independent receipt observer deadline exceeded',
        'forged_target':'Receipt/target observation mismatch',
        'expired_prefix':'Unmatched C TX evidence deadline',
        'unobserved_static':'Unmatched C TX evidence deadline',
        'wire_overflow':'Unmatched C TX storage exhausted',
        'late_wire':'Nonzero C TX at/after fixed endpoint',
    }
    results += [replay(data,k)for k in reasons]
    good=all(r['passed']for r in results[:5]) and all(not r['passed']and
         reasons[r['mutation']]in r['error']and r['report']['sticky_failure']for r in results[5:])
    return dict(passed=good,cases=len(results),positive=5,negative=len(reasons),results=results,
                scope='Simulated journal visibility/TX and callback scheduling from actual source records; not runtime qualification')


if __name__=='__main__':
    out=run(*sys.argv[1:5]);Path(sys.argv[5]).write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(out,indent=2));sys.exit(0 if out['passed']else 1)
