"""Rotational load/deflection at the two mapped stop faces, not a material or hand-force calibration."""
import argparse
import json
from pathlib import Path
import numpy as np
from measure import ref, BIN


def load_result(trial, sign):
    r=json.loads((trial/'result.json').read_bytes())
    if not (r['success'] and r['stop_confirmed'] and r['recording_qualified'] and r['direction']==sign):
        raise ValueError(f'No qualified local protocol at {trial}')
    stages=r['local_input_observation']['transitions']
    expected=[2050+sign*c for c in (31,0,51,0,31,0,51,0)]
    assert [s['ff_code']for s in stages]==expected
    fb=[x for x in map(json.loads,(trial/'feedback.jsonl').open())if x['axis']==2]
    enc=[x for x in map(json.loads,(trial/'output_observations.jsonl').open())if x['axis']==2 and x['register_address']==81 and x['source_id']==r['source']and x['valid']]
    assert enc
    vals=[]
    for j,s in enumerate(stages):
        t=s['wire_time'];end=stages[j+1]['wire_time']if j+1<len(stages)else r['start']+4
        # Same +150 ms settling and final 20 ms exclusion for both faces.
        lo,hi=t+.15,end-.02
        a=[x for x in fb if lo<=x['receive_time']<hi];b=[x for x in enc if lo<=x['rx_steady']*1e-9<hi]
        assert len(a)>80 and len(b)>16 and all(y['feedback_count']==x['feedback_count']+1 for x,y in zip(a,a[1:]))
        vals.append(dict(code=s['ff_code'],n=len(a),n81=len(b),
                         q_motor=float(np.median([x['position'] for x in a])),
                         q_output=float(np.median([x['output_position'] for x in b])),
                         torque=float(np.median([x['torque']for x in a])),
                         span_motor=float(np.ptp([x['position']for x in a])),
                         span_output=float(np.ptp([x['output_position']for x in b]))))
    pairs=[]
    for j in (0,4):
        lo,hi=vals[j],vals[j+2]
        pairs.append(dict(motor_increment_mrad=sign*(hi['q_motor']-lo['q_motor'])*1000,
                          output_increment_mrad=sign*(hi['q_output']-lo['q_output'])*1000,
                          torque_increment_Nm=sign*(hi['torque']-lo['torque']),
                          rest_rebound_mrad=sign*(hi['q_output']-vals[j+3]['q_output'])*1000))
    return dict(trial=trial.name,direction=sign,stages=vals,pairs=pairs,
                raw_feedback=ref(trial/'feedback.jsonl'),output81=ref(trial/'output_observations.jsonl'),
                result=ref(trial/'result.json'),motor_step_mrad=BIN*1000)


if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('--upper',type=Path,required=True);a.add_argument('--lower',type=Path,required=True);a.add_argument('--output',type=Path,required=True);opt=a.parse_args()
    d=dict(positive=load_result(opt.upper,1),negative=load_result(opt.lower,-1),source=ref(__file__),
           scope='Apparent angle/torque increments, including handle, transmission, friction and encoder resolution. No assigned material or extrapolation from a zero denominator.')
    with opt.output.open('x')as f:json.dump(d,f,indent=2,allow_nan=False)
    for k in ('positive','negative'):print(k,d[k]['pairs'])
