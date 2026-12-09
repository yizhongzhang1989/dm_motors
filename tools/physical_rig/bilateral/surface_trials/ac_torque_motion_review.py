"""Full raw-audited fixed torque-input run: held and moving-release review."""
import argparse
import csv
import importlib.util
import json
from pathlib import Path
import numpy as np
from ac_independent_actual_audit import ref, rows
from moving_windows import METRIC, METRIC_SHA
from motion_uniformity import BIN
from ac_takeup_bounded_loading_envelope import validate_plan
from ac_startup_gap_scope import startup_gaps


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
    baseline=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session90-ac-local-damping-model001/C-plan.csv')
    assert ref(baseline)['sha256']=='db0cae816787622664c587a6cab3dede28bfffff58f2f06879783d2078597105'
    with baseline.open()as f:validate_plan(plan,list(csv.DictReader(f)))
    direction=1
    enable=min(proof['a']['enable'],proof['c']['enable_fence'])
    series={};coverage={}
    for a in (1,3):
        selected=[r for r in fb if r['axis']==a]
        retained_gaps=startup_gaps(selected,enable)
        original_count=len(selected)
        selected=[r for r in selected if r['receive_time']>=enable-.020]
        t,q,count=np.array([[r['receive_time'],r['position'],r['feedback_count']] for r in selected]).T
        assert np.all(np.diff(t)>0) and np.all(np.diff(count)==1)
        assert np.max(np.diff(t))<.020
        series[a]=(t,q);coverage[str(a)]=dict(samples=len(t),max_gap_s=float(max(np.diff(t))),
            excluded_pre_enable_samples=original_count-len(selected),retained_startup_gaps=retained_gaps)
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
    for name,lo in [('held',start+20),('Czero',zero),('Coff',off)]:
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
        metric=ref(METRIC),plan=ref(plan_path),coverage=coverage,strict_moving=strict,windows=windows,
        global_recorder_qualified=audit.get('global_recorder_qualified',True),
        strict_moving_all=all(v['passed'] for aa in strict.values() for v in aa.values()),
        all_windows=all(v['passed'] for v in windows),usable_bilateral_qualification=False,
        scope='Fixed staged torque-input diagnostic only; B disabled. Original six held/release ripple gates and acquired-sample moving witnesses. No constant-speed uniformity score; prior low-speed failures remain. No force calibration or usable bilateral qualification.')
    (output/'RESULT.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(3,1,figsize=(10,8),constrained_layout=True)
    for a,(t,q) in series.items():
        sign=direction if a==3 else -direction
        take=(t>=start+25)&(t<=zero+.2)
        axs[0].plot(t[take]-start,sign*(q[take]-np.interp(start,t,q))*1000,label=str(a),lw=.8)
        take=(t>=start+25.15)&(t<zero)
        rr=[r for r in fb if r['axis']==a and start+25.15<=r['receive_time']<zero]
        axs[1].plot([r['receive_time']-start for r in rr],[r['torque'] for r in rr],label=str(a),lw=.8)
        take=(t>=zero-.2)&(t<=zero+5)
        axs[2].plot(t[take]-zero,(q[take]-np.interp(zero,t,q))*1000,label=str(a),lw=.8)
    axs[0].set(xlabel='Time from C start (s)',ylabel='Aligned travel (mrad)',title=trial.name+': complete raw audit')
    axs[1].set(xlabel='Time from C start (s)',ylabel='Reported torque (Nm)')
    axs[2].set(xlabel='Time from first C zero (s)',ylabel='Release displacement (mrad)')
    for ax in axs:ax.grid(alpha=.2);ax.legend()
    fig.savefig(output/'motion.png',dpi=150);plt.close(fig)
    print(json.dumps(dict(strict_moving=strict,windows=windows,all_windows=result['all_windows'],strict_moving_all=result['strict_moving_all'])))


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    for key in ('trial','audit','capture','output'):ap.add_argument('--'+key,required=True)
    a=ap.parse_args();review(a.trial,a.audit,a.capture,a.output)
