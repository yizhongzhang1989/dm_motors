"""Read-only event alignment around changes after compact-position plateaus.

An event is a reported position-code change, not an identified physical slip
onset. All eligible >=40ms plateaus in the original three windows are retained.
Earlier-TX native estimates and reported torque remain distinct observations.
"""
import csv
import json
from pathlib import Path

import numpy as np

from loading_source_diagnosis import checked, reference, stats


FIELDS = ('B_velocity', 'B_reported_torque', 'B_native_estimate',
          'B_native_local', 'B_native_peer', 'B_FF')
LEVELS = (.10, .14, .18)


def analyze(source, out):
    data = json.loads(source.read_text())
    assert reference(data['trace']['path']) == data['trace']
    for value in data['sources']['inputs'].values():
        assert reference(value['path']) == value
    if 'audit' in data['sources']:
        assert checked(data['sources']['audit'])['finite_protocol_qualified']
    values = np.genfromtxt(data['trace']['path'], delimiter=',', names=True)
    t = values['time']; q = values['B']
    assert np.all(np.diff(t)>0) and np.max(np.diff(t))<.020
    assert all(np.all(np.isfinite(values[k])) for k in values.dtype.names)
    dt = np.diff(t); rows = []; aligned = []
    grid = np.arange(-.100, .1001, .002)
    for begin, sign in ((3,-1), (12,1), (21,-1)):
        ix = np.flatnonzero((t>=begin)&(t<begin+5))
        cuts = np.r_[0,np.flatnonzero(np.diff(q[ix])!=0)+1,len(ix)]
        for lo, hi in zip(cuts[:-1],cuts[1:]):
            j = ix[lo:hi]
            if t[j[-1]]-t[j[0]]<.040 or hi==len(ix):
                continue
            event = ix[hi]; zero = t[event]
            if zero-.100<begin or zero+.100>=begin+5:
                continue
            change = sign*(q[event]-q[j[-1]])
            direction = 'forward' if change>0 else 'reverse'
            item = dict(window=begin, observed_event=zero, direction=direction,
                        first_code_step_mrad=change*1000,
                        plateau_begin=t[j[0]], plateau_duration=t[j[-1]]-t[j[0]],
                        B_position=q[j[0]], TX_age_max=float(max(values['TX_age'][j])))
            duration = t[j[-1]]-t[j[0]]
            item['drive_history'] = {}
            for key in ('B_native_estimate', 'B_reported_torque', 'B_FF'):
                force = sign*values[key][j]
                item['drive_history'][key] = dict(summary=stats(force),
                    integral_Nms=float(np.sum(force[:-1]*dt[j[:-1]])),
                    levels=[dict(level=level,
                        above_seconds=float(np.sum((force[:-1]>level)*dt[j[:-1]])),
                        positive_excess_Nms=float(np.sum(np.maximum(force[:-1]-level,0)*dt[j[:-1]])))
                        for level in LEVELS])
            item['intervals'] = []
            for start, end in ((-.040,-.010),(0,.020),(.020,.060)):
                k = (t>=zero+start)&(t<zero+end)
                assert sum(k)>3
                item['intervals'].append(dict(start=start,end=end,
                    values={key:stats(sign*values[key][k]) for key in FIELDS}))
            item['position_progress_mrad'] = {
                key: (sign if key!='C' else -sign)*
                     (np.interp(zero+.060,t,values[key])-np.interp(zero,t,values[key]))*1000
                for key in ('A','B','C')}
            # ZOH for packet-valued fields, interpolation only for position.
            at = np.searchsorted(t,zero+grid,side='right')-1
            entry = dict(window=begin, direction=direction, event=zero,
                         series={key:(sign*values[key][at]).tolist() for key in FIELDS})
            entry['series']['B_progress_mrad'] = (sign*(np.interp(zero+grid,t,q)-q[event])*1000).tolist()
            rows.append(item); aligned.append(entry)
    assert rows
    cohorts=[]
    for begin in (3,12,21):
        for direction in ('forward','reverse'):
            selected=[r for r in rows if r['window']==begin and r['direction']==direction]
            samples=[r for r in aligned if r['window']==begin and r['direction']==direction]
            if not selected:
                cohorts.append(dict(window=begin,direction=direction,count=0));continue
            differences={key:stats([r['intervals'][1]['values'][key]['p05_p50_p95'][1]-
                                     r['intervals'][0]['values'][key]['p05_p50_p95'][1]
                                     for r in selected]) for key in FIELDS}
            cohorts.append(dict(window=begin,direction=direction,count=len(selected),
                plateau_duration=stats([r['plateau_duration']for r in selected]),
                post20_minus_pre40_10_medians=differences,
                B_progress_after60ms=stats([r['position_progress_mrad']['B']for r in selected]),
                drive_history={key:dict(
                    integral_Nms=stats([r['drive_history'][key]['integral_Nms']for r in selected]),
                    above_seconds={str(level):stats([r['drive_history'][key]['levels'][i]['above_seconds']for r in selected])for i,level in enumerate(LEVELS)})
                    for key in ('B_native_estimate','B_reported_torque','B_FF')},
                aligned_percentiles={key:np.percentile([v['series'][key]for v in samples],
                    [25,50,75],axis=0).tolist()for key in samples[0]['series']}))
    return dict(rows=rows,cohorts=cohorts,grid=grid.tolist(),source=reference(source),
                input_trace=data['trace'],script=reference(__file__),
                scope='Observation-time code-change events after >=40ms plateaus; original '
                '3/12/21s windows and all eligible forward/reverse events retained. '
                'Fixed100ms boundary support, no physical slip or friction identification. '
                'Drive levels .10/.14/.18Nm are descriptive, not admission thresholds. '
                'Signed received-TX/feedback native estimates are not calibrated applied torque. '
                'No hardware, model rerun, controller change or acceptance rescoring.')


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser();parser.add_argument('source',type=Path);parser.add_argument('out',type=Path)
    args=parser.parse_args();args.out.mkdir()
    result=analyze(args.source,args.out)
    with (args.out/'RESULT.json').open('x')as stream:
        json.dump(result,stream,indent=2,allow_nan=False)
    print(args.source.parent.name,len(result['rows']),flush=True)
