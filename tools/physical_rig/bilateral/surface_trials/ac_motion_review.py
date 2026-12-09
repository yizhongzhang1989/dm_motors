"""Saved complete AC hardware runs: unchanged ripple/uniformity/moving gates."""
import argparse
import csv
import importlib.util
import json
from pathlib import Path
import numpy as np
from ac_independent_actual_audit import ref, rows
from moving_windows import METRIC, METRIC_SHA
from motion_uniformity import measure, BIN


def review(trial, audit_path, capture_path, output):
    trial,output=Path(trial),Path(output);output.mkdir()
    audit=json.loads(Path(audit_path).read_text());capture=json.loads(Path(capture_path).read_text())
    assert audit['safety_and_stop_audit_passed'] and audit['normal_protocol_completed']
    assert audit['trial']==str(trial.resolve()) and capture['passed'] and capture['full_interval_required']
    assert ref(trial/'RESULT.json')==audit['parent'] and ref(trial/'monitor-result.json')==audit['monitor']
    assert ref(trial/'data/feedback.jsonl')==capture['feedback']
    for role in ('parent','monitor'):assert capture['roles'][role]['full'] is not None
    c=json.loads(Path(audit['config']['path']).read_text());assert ref(audit['config']['path'])==audit['config']
    parent=json.loads((trial/'RESULT.json').read_text());proof=parent['proof'];start=proof['c']['plan_started']
    zero=proof['c']['first_raw_zero'];off=audit['normal_protocol']['C_off']
    fb=rows(trial/'data/feedback.jsonl');native=rows(trial/'data/observations.jsonl')
    for name in ('feedback.jsonl','observations.jsonl'):
        assert ref(trial/'data'/name)==audit['artifacts'][name]
    plan_path=Path(c['producers']['C']['plan']['path']);assert ref(plan_path)==c['producers']['C']['plan']
    with plan_path.open()as f:plan=list(csv.DictReader(f))
    pt=np.array([float(r['time']) for r in plan]);pq=np.array([float(r['position']) for r in plan])
    direction=int(np.sign(pq[4000]-pq[1500]));assert direction in (-1,1)
    series={};coverage={}
    for a in (1,3):
        selected=[r for r in fb if r['axis']==a]
        t,q,count=np.array([[r['receive_time'],r['position'],r['feedback_count']] for r in selected]).T
        assert np.all(np.diff(t)>0) and np.all(np.diff(count)==1)
        assert np.max(np.diff(t))<.020
        series[a]=(t,q);coverage[str(a)]=dict(samples=len(t),max_gap_s=float(max(np.diff(t))))
    plateaus=[]
    for begin,sign in ((3,direction),(12,-direction),(21,direction)):
        grid=start+begin+np.arange(2500)*.002
        pmask=(pt>=begin)&(pt<begin+5);rate=float(np.polyfit(pt[pmask]-begin,pq[pmask]-pq[pmask][0],1)[0])
        assert abs(rate-sign*.02)<1e-5
        metrics={}
        for channel in ('compact','native80'):
            metrics[channel]={}
            for a in (1,3):
                if channel=='compact':t,q=series[a]
                else:
                    selected=[r for r in native if r['axis']==a and r['valid']]
                    t,q=np.array([[r['rx_steady']*1e-9,r['native_position']] for r in selected]).T
                assert np.all(np.diff(t)>0)
                if not t[0]<grid[0]<grid[-1]<t[-1]:
                    assert channel=='native80', 'Primary compact window lacks coverage'
                    metrics[channel][str(a)]=dict(scored=False,uniform_fraction=None,
                        reason='Native auxiliary stream does not cover the full fixed grid; no extrapolation.',
                        first_native=float(t[0]),last_native=float(t[-1]),grid_first=float(grid[0]),grid_last=float(grid[-1]))
                    continue
                used=(t>=grid[0]-.02)&(t<=grid[-1]+.02);gap=float(max(np.diff(t[used])))
                assert gap<.020
                qq=np.interp(grid,t,q)
                value=measure(qq,sample_period=.002,expected_rate=(sign if a==3 else -sign)*.02)
                value.update(max_source_gap_s=gap,OLS_rate_rad_s=float(np.polyfit(grid-grid[0],qq-qq[0],1)[0]))
                metrics[channel][str(a)]=value
        plateaus.append(dict(begin=begin,end=begin+5,requested_C_rate=sign*.02,metrics=metrics))
    strict={}
    for a,(t,q) in series.items():
        sign=direction if a==3 else -direction;spans={}
        for span,bins in ((.02,1),(.1,4)):
            take=np.flatnonzero((t>=zero-span)&(t<zero))
            assert len(take)>2 and t[take[0]]<=zero-span+.005 and zero-t[take[-1]]<.005
            delta=float(sign*(q[take[-1]]-q[take[0]]))
            spans[str(span)]=dict(first=float(t[take[0]]),last=float(t[take[-1]]),samples=len(take),
                delta_bins=delta/BIN,delta_mrad=delta*1000,required_bins=bins,passed=bool(delta>=bins*BIN-1e-8))
        strict[str(a)]=spans
    assert ref(METRIC)['sha256']==METRIC_SHA
    spec=importlib.util.spec_from_file_location('frozen_ac_motion',METRIC)
    metric=importlib.util.module_from_spec(spec);spec.loader.exec_module(metric)
    windows=[];limits=[.5,.5,.5,.3,.4,3.]
    for name,lo in [('steady1',start+3),('steady2',start+12),('steady3',start+21),('Czero',zero),('Coff',off)]:
        grid=lo+np.arange(2500)*.002
        assert all(t[0]<grid[0]<grid[-1]<t[-1] for t,q in series.values())
        q={a:np.interp(grid,t,p) for a,(t,p) in series.items()}
        mm={k:metric.metric(value) for k,value in dict(A=q[1],C=q[3],relative=q[1]+q[3]).items()}
        rel=mm['relative']
        values=[mm[k]['rms_3_80']*1000 for k in ('A','C','relative')]+[
            rel[k]*1000 for k in ('worst_4hz_band_rms_rad','rms_25_38','peak_to_peak')]
        windows.append(dict(name=name,begin=lo,end=lo+5,values_mrad=values,limits_mrad=limits,
            passed=all(v<=lim for v,lim in zip(values,limits)),
            excursion_mrad={str(a):float(max(abs(v-v[0]))*1000) for a,v in q.items()}))
    result=dict(source=ref(__file__),trial=str(trial),raw_audit=ref(audit_path),capture_audit=ref(capture_path),
        metric=ref(METRIC),plan=ref(plan_path),coverage=coverage,plateaus=plateaus,strict_moving=strict,windows=windows,
        all_uniform=all(v['passed'] for row in plateaus for v in row['metrics']['compact'].values()),
        strict_moving_all=all(v['passed'] for aa in strict.values() for v in aa.values()),
        all_windows=all(v['passed'] for v in windows),usable_bilateral_qualification=False,
        scope='Complete raw-audited AC loading only. B remains disabled. Same six ripple gates and uniformity requirements. Strict pre-zero motion uses acquired samples only; no friction/force calibration or bilateral contact qualification.')
    (output/'RESULT.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(3,1,figsize=(10,8),constrained_layout=True)
    for a,(t,q) in series.items():
        sign=direction if a==3 else -direction
        take=(t>=start)&(t<=zero+5)
        axs[0].plot(t[take]-start,sign*(q[take]-np.interp(start,t,q))*1000,label=str(a),lw=.8)
        take=(t>=start+3)&(t<start+8)
        axs[1].plot(t[take]-start-3,sign*(q[take]-np.interp(start+3,t,q))*1000-.02*(t[take]-start-3)*1000,label=str(a),lw=.8)
        take=(t>=zero-.2)&(t<=zero+5)
        axs[2].plot(t[take]-zero,(q[take]-np.interp(zero,t,q))*1000,label=str(a),lw=.8)
    axs[0].set(xlabel='Time from C start (s)',ylabel='Aligned travel (mrad)',title=trial.name+': complete raw audit')
    axs[1].set(xlabel='Time within first plateau (s)',ylabel='Travel minus request (mrad)')
    axs[2].set(xlabel='Time from first C zero (s)',ylabel='Release displacement (mrad)')
    for ax in axs:ax.grid(alpha=.2);ax.legend()
    fig.savefig(output/'motion.png',dpi=150);plt.close(fig)
    print(json.dumps(dict(uniform=[{k:{a:x['uniform_fraction'] for a,x in v.items()} for k,v in row['metrics'].items()}for row in plateaus],
        strict_moving=strict,windows=windows,all_uniform=result['all_uniform'],all_windows=result['all_windows'],strict_moving_all=result['strict_moving_all'])))


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    for key in ('trial','audit','capture','output'):ap.add_argument('--'+key,required=True)
    a=ap.parse_args();review(a.trial,a.audit,a.capture,a.output)
