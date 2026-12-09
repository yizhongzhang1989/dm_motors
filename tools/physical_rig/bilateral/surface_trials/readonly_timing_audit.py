"""Summarize paired acquisition/callback clocks without inventing TX association."""
import argparse
import gzip
import json
from pathlib import Path
import numpy as np
from readonly_timing_probe import ref, write


def stats(values, scale=1.):
    a = np.asarray(values)*scale
    return dict(n=len(a), p50=float(np.percentile(a, 50)), p95=float(np.percentile(a, 95)),
                p99=float(np.percentile(a, 99)), maximum=float(np.max(a))) if len(a) else None


def audit(folder):
    p = Path(folder)
    meta = json.loads((p/'RESULT.json').read_text())
    with gzip.open(p/'trace.jsonl.gz', 'rt') as f:
        rows = [json.loads(line) for line in f]
    assert not meta['error'] and not meta['failures'] and all(x['returncode']==0 for x in meta['children'])
    assert not any(r['kind'] in ('target', 'native') or
                   r['kind']=='control' and r['request_kind']!=4 for r in rows)
    load = meta['load_started']
    windows = dict(baseline=(meta['started']+1., load), loaded=(load+1.5, meta['ended']-.5))
    if meta.get('pause'):
        pause=meta['pause']
        windows.update(paused=(pause['stopped'],pause['resumed']),
                       recovered=(pause['resumed'],meta['ended']-.5))
    results = {}
    for label, (lo, hi) in windows.items():
        selected = [r for r in rows if lo<=r['callback']<hi]
        result = dict(window=[lo, hi], elapsed=hi-lo, delays_ms={}, acquisition_gaps_ms={})
        for kind in ('submission', 'TX', 'RX', 'feedback'):
            for axis in (1, 2, 3):
                group = [r for r in selected if r['kind']==kind and
                    (r['axis']==axis if kind=='feedback' else
                     r['id']==2047 and bytes.fromhex(r['data'])[0]==axis if kind!='RX' else
                     r['id']==0 and bytes.fromhex(r['data'])[0]&15==axis)]
                stamp = 'sent' if kind=='submission' else 'ns'
                times = [r[stamp]*1e-9 for r in group]
                key = kind+'_'+str(axis)
                result['delays_ms'][key] = stats([r['callback']-t for r, t in zip(group, times)], 1000.)
                result['acquisition_gaps_ms'][key] = stats(np.diff(times), 1000.)
        results[label] = result
    observers = {}
    for role in ('parent', 'monitor'):
        x=json.loads((p/(role+'.json')).read_text())
        observers[role]=dict(cpu_cores_average=x['cpu_seconds']/x['elapsed'],
            pumps_per_s=x['pumps']/x['elapsed'], idle_waits=x['idle_waits'],
            failure=x['proof']['failure'], raw=x['closure']['raw'], errors=x['closure']['errors'])
    return dict(folder=str(p), result=ref(p/'RESULT.json'), trace=ref(p/'trace.jsonl.gz'),
        windows=results, observers=observers, idle_wait_s=meta['idle_wait_s'],pause=meta.get('pause'),
        scope='Callback delay and acquisition cadence only. A bus submission callback is not broker arrival; identical polling frames cannot uniquely join submission to TX. Sequential short windows do not prove causation or active-control reliability.')


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--folders', nargs='+', required=True);p.add_argument('--output',required=True)
    a=p.parse_args();write(a.output, dict(source=ref(__file__), runs=[audit(f) for f in a.folders]))
