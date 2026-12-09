"""Saved bidirectional surface/free-space evidence; no ROS, no commands.

Use a 500 Hz common acquisition-time grid only where actual counters and
interpolation support are continuous. Compute drive-side reported effort, not
calibrated hand force. No numerical differentiation of quantized velocity.
"""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np


AXES = (1, 2, 3)
LOWER = -334.6786850441074
UPPER = -328.99126610741183
BIN = 25 / 65535
DT = .002


def ref(path):
    path = Path(path).resolve()
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b''):
            h.update(chunk)
    return dict(path=str(path), sha256=h.hexdigest())


def percentile(x, p):
    return float(np.percentile(x,p))


def measure(trial):
    read=lambda p: json.loads((trial/p).read_bytes())
    mon=read('monitor-result.json');parent=read('result.json')
    if not (mon['success'] and parent['execution_complete'] and mon['stop_confirmed'] and parent['parent_stop_confirmed']):
        raise ValueError(f'Cannot score incomplete physical trial: {trial}')
    start=mon['C26']['plan_started'];release=mon['C_release_acquisition']
    rel_time=np.arange(-100, 13000)*DT
    grid=start+rel_time
    records={i:[] for i in AXES}
    for line in (trial/'data/feedback.jsonl').open():
        v=json.loads(line)
        if grid[0]-.025<=v['receive_time']<=grid[-1]+.025:
            records[v['axis']].append((v['receive_time'],v['position'],v['velocity'],v['torque'],v['feedback_count']))
    pos,vel,tor,N={},{},{},{}
    for i,rs in records.items():
        t,q,v,tau,count=np.array(rs).T
        if not (t[0]<=grid[0]<grid[-1]<=t[-1] and np.all(np.diff(t)>0)
                and max(np.diff(t))<.020 and np.all(np.diff(count)==1)):
            raise ValueError(f'{trial}: no continuous position/effort evidence for axis {i}')
        pos[i],vel[i],tor[i]=[np.interp(grid,t,arr) for arr in (q,v,tau)]
        N[i]=dict(samples=len(t),max_gap_s=float(max(np.diff(t))))
    whole=rel_time>=0
    q0={i:float(np.median(pos[i][(rel_time>=-.1)&(rel_time<0)]))for i in AXES}
    p=parent['actual_parameters'];windows={}
    bounds={'load_ramp':(1,7),'load_hold':(7,8),'reverse_ramp':(8,20),'reverse_hold':(20,21),'return':(21,26)}
    for stage,(lo,hi) in bounds.items():
        mask=(rel_time>=lo)&(rel_time<hi);qa,qb,qc=(pos[i][mask]for i in AXES)
        windows[stage]=dict(
            **{f'{name}_span_mrad':float(1000*np.ptp(x))for name,x in [('A',qa),('B',qb),('C',qc)]},
            C_reported_abs_Nm_median=percentile(abs(tor[3][mask]),50),C_reported_abs_Nm_p95=percentile(abs(tor[3][mask]),95),
            C_reported_signed_Nm_median=percentile(tor[3][mask],50),
            C_signed_work_J=float(np.sum(.5*(tor[3][mask][1:]+tor[3][mask][:-1])*np.diff(qc))),
            B_reported_signed_Nm_median=percentile(tor[2][mask],50),
            sync_abs_median_mrad=percentile(1000*abs((qa-q0[1])-(qb-q0[2])),50))
    # A two-code excursion persisting for 50 ms, independently measured from the initial
    # position on each axis. A single noisy code cannot mark breakaway.
    first={}
    for i in AXES:
        sense=-1 if i!=3 else 1
        passed=(rel_time>=1)&(rel_time<8)&(sense*(pos[i]-q0[i])>=2*BIN-1e-10)
        starts=np.flatnonzero(np.convolve(passed.astype(int),np.ones(25,dtype=int),'valid')==25)
        if len(starts):
            j=starts[0];first[i]=dict(elapsed=float(rel_time[j]),C_reported_Nm=float(tor[3][j]),
                                    C_median_50ms_Nm=float(np.median(tor[3][j:j+25])))
        else:first[i]=None
    wallgap=np.minimum(pos[2][whole]-LOWER,UPPER-pos[2][whole])
    return dict(trial=trial.name,params={k:p[k] for k in ('stiffness','local_damping','coupling_damping','research_profile')},
        start=start,Coff_s=mon['stop_requested']-release,origins=q0,
        span_mrad={i:float(1e3*np.ptp(pos[i][whole]))for i in AXES},min_gap_either_wall_rad=float(np.min(wallgap)),
        gap_to_lower_end_rad=float(pos[2][-1]-LOWER),lower_mapped_bin=LOWER,upper_mapped_bin=UPPER,
        windows=windows,first_two_code_motion=first,grid_support=N,
        capture={s:ref(trial/s)for s in ('result.json','monitor-result.json','data/feedback.jsonl','C-plan.csv')})


if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('trials',nargs='+',type=Path);a.add_argument('--output',type=Path,required=True)
    opt=a.parse_args();d=[measure(p)for p in opt.trials]
    with opt.output.open('x') as out:json.dump(dict(measurements=d,script=ref(__file__),scope='Reported C motor torque is not externally measured handle reaction; tiny motions are resolution-limited. Direction conventions in breakaway calculation are for positive-C / negative-B loading.'),out,indent=2,allow_nan=False)
    for x in d:print(x['trial'],x['span_mrad'],x['min_gap_either_wall_rad'],x['windows']['load_hold']['C_reported_abs_Nm_median'],x['first_two_code_motion'])
