"""Score finite AC model records using acquired pre-zero samples and old gates."""
import argparse
import csv
import importlib.util
import json
from pathlib import Path
import numpy as np
from ac_independent_actual_audit import ref
from moving_windows import METRIC, METRIC_SHA


def score(folder, output):
    folder=Path(folder);source=json.loads((folder/'RESULT.json').read_text())
    assert source['completed'] and not source['hardware_admission']
    assert ref(METRIC)['sha256']==METRIC_SHA
    spec=importlib.util.spec_from_file_location('fixed98metric',METRIC)
    metric=importlib.util.module_from_spec(spec);spec.loader.exec_module(metric)
    rows=[]
    for item in source['rows']:
        run_path=Path(item['run']['path']);assert ref(run_path)==item['run']
        case=run_path.parent
        summary=json.loads(Path(item['metrics']['path']).read_text())
        assert ref(item['metrics']['path'])==item['metrics']
        rx=list(csv.DictReader((case/'trace.csv.rx.csv').open()))
        series={a:np.array([[float(r['delivery_time']),float(r['q'])] for r in rx if int(r['axis'])==a]).T
                for a in (1,3)}
        moving={};zero=summary['C_zero_applied']
        for a,(t,q) in series.items():
            assert max(np.diff(t))<.020
            sign=1 if a==1 else -1
            spans={}
            for span,minimum in ((.02,1),(.1,4)):
                take=np.flatnonzero((t>=zero-span)&(t<zero))
                assert len(take)>2 and t[take[0]]<=zero-span+.005 and zero-t[take[-1]]<.005
                bins=sign*(q[take[-1]]-q[take[0]])/(25/65535)
                spans[str(span)]=dict(first=float(t[take[0]]),last=float(t[take[-1]]),
                    samples=len(take),bins=float(bins),required_bins=minimum,passed=bool(bins>=minimum-1e-8))
            moving[str(a)]=spans
        windows=[];limits=[.5,.5,.5,.3,.4,3.]
        for name,lo in [('steady1',summary['go_time']+3),('steady2',summary['go_time']+12),
                        ('steady3',summary['go_time']+21),('Czero',zero),('Coff',summary['C_off_feedback'])]:
            grid=lo+np.arange(2500)/500
            assert all(t[0]<grid[0]<grid[-1]<t[-1] for t,q in series.values())
            q={a:np.interp(grid,t,p) for a,(t,p) in series.items()}
            scores={k:metric.metric(v) for k,v in dict(A=q[1],C=q[3],relative=q[1]+q[3]).items()}
            rel=scores['relative']
            values=[scores[k]['rms_3_80']*1000 for k in ('A','C','relative')]+[
                rel[k]*1000 for k in ('worst_4hz_band_rms_rad','rms_25_38','peak_to_peak')]
            windows.append(dict(name=name,begin=lo,end=lo+5,values_mrad=values,limits_mrad=limits,
                                passed=all(v<=lim for v,lim in zip(values,limits))))
        rows.append(dict(case=case.name,profile=item['profile'],factor=item['factor'],friction=item['friction'],
            physical_guard_pass=item['guards_passed'],uniformity_all=item['motion']['all_uniform'],
            strict_moving=moving,strict_moving_all=all(v['passed'] for aa in moving.values() for v in aa.values()),
            windows=windows,all_windows=all(v['passed'] for v in windows),
            input=ref(case/'trace.csv.rx.csv'),metrics=item['metrics']))
    result=dict(completed=True,source=ref(__file__),model_result=ref(folder/'RESULT.json'),metric=ref(METRIC),
        rows=rows,hardware_admission=False,
        correction='Supersedes only provisional moving_release in model RESULT: use acquired samples strictly before first raw zero, with no interpolation at the interval boundary. Full physics, raw packet reconstruction and uniformity unchanged.',
        scope='Original six ripple gates, five windows, and strict acquired-sample moving endpoint. AC relative position is A+C, diagnostic only; B disabled and no bilateral/contact qualification.')
    with Path(output).open('x') as out:json.dump(result,out,indent=2,allow_nan=False);out.write('\n')
    for pair in ((164,164),(246,128),(328,128)):
        rr=[r for r in rows if r['profile']==list(pair)]
        print(json.dumps(dict(profile=pair,cases=len(rr),uniform=sum(r['uniformity_all'] for r in rr),
            moving=sum(r['strict_moving_all'] for r in rr),all_windows=sum(r['all_windows'] for r in rr),
            window_passes={name:sum(next(x['passed'] for x in r['windows'] if x['name']==name) for r in rr)
                           for name in ('steady1','steady2','steady3','Czero','Coff')})))


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--folder',required=True);ap.add_argument('--output',required=True)
    args=ap.parse_args();score(args.folder,args.output)
