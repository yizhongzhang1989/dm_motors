"""Review saved contact withdrawals and recorder-causal moving-unload windows.

No motor I/O or new qualification. Geometric proximity is not measured contact
force; recorder arrival times are not a release supervisor's deadline proof.
"""
import json
from collections import deque
from pathlib import Path

from large_release_measure import checked_json, ref
from withdrawal_motion import analyze, POSITION_BIN


def review(dispatch_path, face, output):
    dispatch_path=Path(dispatch_path);output=Path(output);output.mkdir()
    dispatch=checked_json(ref(dispatch_path));assert dispatch['completed']
    audit=checked_json(dispatch['raw']);assert audit['completed'] and audit['finite_protocol_qualified']
    manifest=checked_json(audit['input_manifest']);trial=Path(manifest['trial_directory'])
    actual=checked_json(manifest['files']['result.json'])
    feedback_ref=manifest['files']['data/feedback.jsonl'];assert ref(feedback_ref['path'])==feedback_ref
    assert face in ('upper','lower')
    zero=audit['C_zero_FD']['first_raw_zero'];start=actual['start']
    projection=dict(trial=trial.name,audit=dispatch['raw'],zero_origin=zero,
        sources={'data/feedback.jsonl':feedback_ref},
        scope='Minimal source projection from existing passed raw audit for unchanged withdrawal_motion; no new measurement or score.')
    p=output/'AUDIT-PROJECTION.json'
    with p.open('x')as h:json.dump(projection,h,indent=2,allow_nan=False)
    fixed=analyze(p)
    records=[json.loads(line)for line in Path(feedback_ref['path']).open()]
    assert all(row['host_time']>=row['receive_time'] for row in records)
    records.sort(key=lambda row:row['host_time'])
    histories={axis:deque()for axis in (1,2,3)};near_face=False;opportunities=[];evaluated=0
    boundary=-328.99126610741183 if face=='upper'else -334.6786850441074
    sign=-1 if face=='upper'else 1
    for row in records:
        now=row['host_time'];axis=row['axis'];history=histories[axis]
        if history:assert row['receive_time']>=history[-1]['receive_time']
        history.append(row)
        for h in histories.values():
            while h and h[0]['receive_time']<now-.020:h.popleft()
        if axis==2 and start<=row['receive_time']<zero:
            clearance=sign*(row['position']-boundary)
            if clearance<=2*POSITION_BIN:near_face=True
        # The saved force program begins unloading at8s. Ignore the terminal
        # mixed-state period, and never use post-zero or future-arrival rows.
        if not(start+8<=now<min(start+25.9,zero)) or not near_face:continue
        evaluated+=1;qualified=True;axes={}
        for i,h in histories.items():
            if len(h)<5 or now-h[0]['receive_time']<.015 or now-h[-1]['receive_time']>=.020:
                qualified=False;break
            if any(not r['absolute_position_valid'] or not r['target_active']for r in h):
                qualified=False;break
            if any(b['feedback_count']!=a['feedback_count']+1 or not(0<b['receive_time']-a['receive_time']<.020)for a,b in zip(h,list(h)[1:])):
                qualified=False;break
            delta=h[-1]['position']-h[0]['position'];direction=sign if i in (1,2)else -sign
            if direction*delta<POSITION_BIN-1e-8:qualified=False;break
            axes[str(i)]=dict(samples=len(h),delta_mrad=delta*1000,last_age_ms=(now-h[-1]['receive_time'])*1000,
                last_feedback_count=h[-1]['feedback_count'],latest_host_time=h[-1]['host_time'])
        if not qualified:continue
        clearance=sign*(histories[2][-1]['position']-boundary)
        if clearance<2*POSITION_BIN:continue
        opportunities.append(dict(host_time=now,relative_time=now-start,clearance_mrad=clearance*1000,axes=axes))
    clusters=[]
    for row in opportunities:
        if not clusters or row['host_time']-clusters[-1]['last']['host_time']>.004:
            clusters.append(dict(first=row,last=row,recorded_ticks=1))
        else:clusters[-1]['last']=row;clusters[-1]['recorded_ticks']+=1
    result=dict(trial=trial.name,face=face,dispatch=ref(dispatch_path),audit=dispatch['raw'],actual=manifest['files']['result.json'],
        feedback=feedback_ref,projection=ref(p),fixed_withdrawal=fixed,
        recorder_causal_scan=dict(begin_s=8.,end_s=25.9,prior_geometric_near_face=near_face,evaluated_recorded_ticks=evaluated,
            eligible_recorded_ticks=len(opportunities),clusters=clusters),
        helper=ref(Path(__file__).with_name('withdrawal_motion.py')),script=ref(__file__),hardware_admission=False,
        scope='Retains original passed protocol and scores; adds strictly pre-zero motion classification. Scan uses only packets already received by this recorder at each host timestamp, valid20ms contiguous histories, inward netmotion≥onecode on all3axes, prior within2codes of mapped face and currentB clearance≥2codes. Overlapping ticks are not repetitions. Geometric observations are not measured force/contact, and recorded availability is not a live supervisor timing qualification. No new protocol or hardware selected.')
    with(output/'RESULT.json').open('x')as h:json.dump(result,h,indent=2,allow_nan=False)
    return result


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('dispatch',type=Path);p.add_argument('face',choices=('upper','lower'));p.add_argument('output',type=Path)
    args=p.parse_args();r=review(args.dispatch,args.face,args.output)
    print(r['trial'],r['face'],'fixed zero all-moving20ms',r['fixed_withdrawal']['all_axes_net_motion_final20ms'],
        'recorded inward windows',len(r['recorder_causal_scan']['clusters']))
