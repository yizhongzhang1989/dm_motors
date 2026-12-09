"""Reported C port effort and travel in the saved free oscillation cycles.
Position smoothing is used only for the path-length/work proxy, never for a guard.
"""
import argparse,json
from pathlib import Path
import numpy as np
from scipy.signal import savgol_filter
from measure import ref,LOWER,UPPER


def score(p, allow_complete_motion_prefix=False, *, frequency=.1):
    if frequency not in (.1, .5):
        raise ValueError('Only the separately specified 0.1 and 0.5 Hz strokes are supported')
    mon=json.loads((p/'monitor-result.json').read_bytes());parent=json.loads((p/'result.json').read_bytes())
    motion_complete = mon['success'] and parent['execution_complete']
    if not (mon['stop_confirmed'] and parent['parent_stop_confirmed']):
        raise ValueError(f'Final disabled state unconfirmed: {p}')
    if not motion_complete and not allow_complete_motion_prefix:
        raise ValueError(f'No completed withdrawal: {p}')
    producer=json.loads((p/'producer-summary.json').read_bytes())
    if not (mon['C26']['plan_started'] and producer['success'] and producer['actual_duration']>=26.
            and mon['stop_requested']>=mon['C26']['plan_started']+26.):
        raise ValueError(f'Incomplete motion waveform; cannot compare its two cycles: {p}')
    start=mon['C26']['plan_started'];axes={i:[] for i in (1,2,3)}
    for r in map(json.loads,(p/'data/feedback.jsonl').open()):
        if start-.1<r['receive_time']<start+26.1:axes[r['axis']].append((r['receive_time']-start,r['position'],r['torque'],r['feedback_count']))
    t=np.arange(13000)/500;pos={};eff={}
    for i,rs in axes.items():
        ti,q,tau,count=np.array(rs).T
        assert np.all(np.diff(ti)>0) and max(np.diff(ti))<.020 and np.all(np.diff(count)==1) and ti[0]<0 and ti[-1]>t[-1]
        pos[i]=np.interp(t,ti,q);eff[i]=np.interp(t,ti,tau)
    gap=float(min(min(pos[2]-LOWER),min(UPPER-pos[2])));assert gap>.10
    # Validate the selected waveform against every saved plan sample, so a
    # different period cannot silently be scored as this experiment.
    import csv
    import stroke as slow
    import rate_stroke as faster
    waveform = slow if frequency == .1 else faster
    with (p/'C-plan.csv').open() as stream:
        plan = list(csv.DictReader(stream))
    assert len(plan) == 13001
    anchor = int((float(plan[0]['position']) + 12.5) * 65535 / 25)
    for i, row in enumerate(plan):
        assert float(row['time']) == i / 500.
        assert int((float(row['position']) + 12.5) * 65535 / 25) == waveform.code(anchor, i)
    cfg=parent['actual_parameters'];out=[]
    period = 1. / frequency
    for cycle in range(round(20 * frequency)):
        win=(t>=1+period*cycle)&(t<1+period*(cycle+1))
        qpos=savgol_filter(pos[3],101,2);delta=np.diff(qpos[win]);tau=eff[3][win];tave=(tau[1:]+tau[:-1])/2
        dist=sum(abs(delta));work=sum(tave*delta)
        # Fourier fundamental amplitudes on exactly one full cycle (including
        # the small end envelope), not a gain fit across different speed traces.
        amp=lambda x:float(2*abs(np.mean((x[win]-np.mean(x[win]))*np.exp(-2j*np.pi*frequency*t[win]))))
        out.append(dict(cycle=cycle+1,A_span_mrad=float(np.ptp(pos[1][win])*1000),
                        B_span_mrad=float(np.ptp(pos[2][win])*1000),C_span_mrad=float(np.ptp(pos[3][win])*1000),
                        C_displacement_fundamental_mrad=amp(pos[3])*1000,A_displacement_fundamental_mrad=amp(pos[1])*1000,
                        B_displacement_fundamental_mrad=amp(pos[2])*1000,C_reported_effort_fundamental_Nm=amp(eff[3]),
                        C_abs_effort_median_Nm=float(np.median(abs(tau))),C_abs_effort_p95_Nm=float(np.percentile(abs(tau),95)),
                        C_signed_work_J=float(work),C_positive_work_J=float(np.sum(np.maximum(tave*delta,0))),
                        C_smoothed_path_rad=float(dist),C_work_per_path_Nm=float(work/dist)if dist else None))
    return dict(trial=p.name,frequency_hz=frequency,full_protocol_passed=motion_complete,release_window_qualified=motion_complete,profile=cfg['research_profile'],K=cfg['stiffness'],B=cfg['local_damping'],D=cfg['coupling_damping'],
                minimum_geometric_clearance_rad=gap,cycles=out,plan=ref(p/'C-plan.csv'),feedback=ref(p/'data/feedback.jsonl'),
                scope='Same requested relative C stroke; measured motion, including actual C amplitude, is reported. C is coupled actuator, not force at the human grip.')


if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('trials',nargs='+',type=Path);a.add_argument('--output',type=Path,required=True);a.add_argument('--allow-complete-motion-prefix',action='store_true');a.add_argument('--frequency',type=float,choices=(.1,.5),default=.1);v=a.parse_args()
    res=[score(t,v.allow_complete_motion_prefix,frequency=v.frequency) for t in v.trials]
    with v.output.open('x')as f:json.dump(dict(measurements=res,source=ref(__file__)),f,indent=2,allow_nan=False)
    for r in res:print(r['trial'],[(round(x['A_span_mrad'],2),round(x['B_span_mrad'],2),round(x['C_span_mrad'],2),round(x['C_abs_effort_p95_Nm'],3))for x in r['cycles']])
