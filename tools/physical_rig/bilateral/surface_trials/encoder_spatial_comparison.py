"""Retrospective raw-audited observation map; never a physical-angle calibration.

Learn one fixed5mrad spatial map from a specified independent B record.
No per-validation offset, lag, gain or refit. Compact interpolation uses both
neighboring received samples offline; it is not a causal hardware estimator.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np


def reference(path):
    path=Path(path)
    return dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def checked(ref):
    assert reference(ref['path'])==ref
    return json.loads(Path(ref['path']).read_text())


def load(audit_ref):
    audit=checked(audit_ref)
    assert audit['audit_passed'] and audit['finite_protocol_complete']
    source=audit['source']
    for ref in source.values():assert reference(ref['path'])==ref
    result=checked(source['result.json'])
    fb=[v for v in map(json.loads,Path(source['feedback.jsonl']['path']).open())if v['axis']==2]
    output=[v for v in map(json.loads,Path(source['output_observations.jsonl']['path']).open())if v['valid']]
    t=np.array([v['receive_time']for v in fb]);q=np.array([v['position']for v in fb])
    ot=np.array([v['rx_steady']*1e-9 for v in output]);oq=np.array([v['output_position']for v in output])
    assert len(ot)>100 and np.all(np.diff(ot)>0) and max(np.diff(ot))<.02
    assert t[0]<=ot[0] and t[-1]>=ot[-1] and np.all(np.diff(t)>0) and max(np.diff(t))<.02
    edge=result['edge_observation'];go=result['start'];drive=edge['drive_started'];end=edge['decision']['received'];fd=audit['first_FD_TX']
    windows=[dict(name='baseline',begin=go+.05,end=drive-.05),dict(name='motion',begin=drive,end=end),dict(name='tail',begin=fd+.05,end=min(ot[-1],t[-1])-.02)]
    for window in windows:window['recorded_time_window_available']=bool(window['begin']<window['end'])
    return dict(audit=audit_ref,result=source['result.json'],source=source,t=t,q=q,ot=ot,oq=oq,
                compact_at_output_RX=np.interp(ot,t,q),windows=windows,drive=drive,end=end)


def assess(inp,table,offset):
    q=inp['compact_at_output_RX'];truth=inp['oq'];support=(q>=table[0]['compact_mean'])&(q<=table[-1]['compact_mean'])
    predicted=q+np.interp(q,[v['compact_mean']for v in table],[v['offset_median']for v in table])
    reports=[]
    for win in inp['windows']:
        selected=(inp['ot']>=win['begin'])&(inp['ot']<win['end']);mask=selected&support
        row=dict(**win,total_samples=int(selected.sum()),samples=int(mask.sum()),coverage=float(mask.sum()/selected.sum())if selected.sum()else 0.,models={})
        for name,value in [('identity',q),('constant_training_offset',q+offset),('fixed5mrad_training_map',predicted)]:
            err=(value[mask]-truth[mask])*1000
            row['models'][name]=dict(RMS_mrad=float(np.sqrt(np.mean(err**2))),max_abs_mrad=float(np.max(abs(err))),median_error_mrad=float(np.median(err)))if len(err)else None
        row['old_observation_criteria_applied']=dict(minimum_samples=25 if win['name']!='motion'else 20,coverage_required=1.,RMS_mrad_max=1.6,max_abs_mrad_max=3.2)
        met=row['models']['fixed5mrad_training_map']
        row['map_passes_old_observation_criteria']=bool(met is not None and row['samples']>=row['old_observation_criteria_applied']['minimum_samples']and row['coverage']==1. and met['RMS_mrad']<=1.6 and met['max_abs_mrad']<=3.2)
        reports.append(row)
    return reports,predicted,support


def run(training_ref,validation_ref,out):
    assert not out.exists();out.mkdir()
    intent=dict(training=training_ref,validation=validation_ref,source=reference(__file__),grid_spacing=.005,minimum_bin_samples=2,
        training_window='constantdrive begin+150ms to decision-50ms',fit='median(output81 - compact_at_same_RX) in fixedglobal5mrad bins; interpolate between bin compact means',
        validation_windows='baselineGO+.05to drive-.05; all drive to decision; tailFD+.05 tolastoutputRX-.02',
        scope='Retrospective fixed-form observation model, not prospective: overlapping behavior was explored before this analysis. No validation offset/lag/gain/refit. No actuator-motion prediction or physicalcalibration/hardwareadmission.')
    (out/'INTENT.json').write_text(json.dumps(intent,indent=2)+'\n')
    train=load(training_ref);valid=load(validation_ref);mask=(train['ot']>=train['drive']+.15)&(train['ot']<train['end']-.05)
    tq=train['compact_at_output_RX'][mask];to=train['oq'][mask];indices=np.floor(tq/.005).astype(np.int64);table=[]
    for index in sorted(set(indices)):
        chosen=indices==index
        if chosen.sum()<2:continue
        table.append(dict(index=int(index),left=float(index*.005),right=float((index+1)*.005),samples=int(chosen.sum()),compact_mean=float(np.mean(tq[chosen])),offset_median=float(np.median(to[chosen]-tq[chosen])),offset_span=float(np.ptp(to[chosen]-tq[chosen]))))
    assert len(table)>10 and np.all(np.diff([v['compact_mean']for v in table])>0)
    constant=float(np.median(to-tq));model=dict(training=training_ref,table=table,constant_offset=constant,support=[table[0]['compact_mean'],table[-1]['compact_mean']],no_extrapolation=True)
    (out/'MODEL.json').write_text(json.dumps(model,indent=2)+'\n')
    reports=[]
    for name,inp in [('training395',train),('validation396',valid)]:
        metrics,predicted,support=assess(inp,table,constant)
        path=out/(name+'.csv')
        with path.open('x',newline='')as f:
            writer=csv.writer(f);writer.writerow(['rx_time','from_drive','compact','output81','predicted81','within_training_support']);writer.writerows(zip(inp['ot'],inp['ot']-inp['drive'],inp['compact_at_output_RX'],inp['oq'],predicted,support))
        reports.append(dict(name=name,audit=inp['audit'],windows=metrics,trace=reference(path)))
    report=dict(completed=True,intent=reference(out/'INTENT.json'),model=reference(out/'MODEL.json'),rows=reports,
        validation_all_windows_pass=all(v['map_passes_old_observation_criteria']for v in reports[1]['windows']),
        hardware_admission=False,physical_angle_calibrated=False,actuator_motion_prediction=False)
    (out/'RESULT.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('training',type=Path);parser.add_argument('validation',type=Path);parser.add_argument('out',type=Path);args=parser.parse_args()
    result=run(reference(args.training),reference(args.validation),args.out)
    for row in result['rows']:print(row['name'],row['windows'])
