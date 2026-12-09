"""Reconstruct finite events, shelf force and gate from saved model inputs."""
import csv
import json
from pathlib import Path
import numpy as np
from slave_progress_replay import ref


def replay(path):
    path = Path(path)
    gate = list(csv.DictReader(path.with_name(path.name + '.spring-gate.csv').open()))
    power = list(csv.DictReader(path.with_name(path.name + '.power-control.csv').open()))
    control = {round(float(r['time'])*32000): r for r in
               csv.DictReader(path.with_name(path.name + '.control.csv').open())}
    summary = json.loads(path.with_name(path.name + '.ac-contact-summary.json').read_text())
    a = [r for r in power if r['axis']=='1']
    b = [r for r in power if r['axis']=='2']
    assert len(gate)==len(a)==len(b)>15000 and summary['protocol_complete']
    t=np.array([float(r['time']) for r in gate])
    qa=np.array([float(r['a_position']) for r in gate])
    spring=np.array([float(r['spring_b']) for r in gate])
    grant=np.array([float(r['grant']) for r in gate])
    boost=np.array([float(r['extra_b']) for r in gate])
    assert np.all(np.isfinite([t,qa,spring,grant,boost]))
    assert np.all(np.diff(t)>=0) and max(np.diff(t))<=.020+1e-12
    qb=[]
    for g,left,right in zip(gate,a,b):
        assert g['tick']==left['tick']==right['tick']
        assert float(left['nominal_extra'])==0 and float(right['nominal_extra'])==float(g['extra_b'])
        assert left['other_fields_equal']==right['other_fields_equal']=='1'
        c=control[int(g['tick'])]
        assert c['available']=='1' and float(c['common_time'])==float(g['time'])
        assert float(c['position1'])==float(g['a_position'])
        for r in (left,right):
            assert float(r['raw_difference'])==float(g['a_position'])
            assert float(r['selected_input_difference'])==float(g['time'])
        qb.append(float(c['position2']))
    # Extract displacement events from input positions, never recorded grants.
    anchor_t,anchor_q=t[0],qa[0];events=[]
    for i in range(1,len(t)):
        if t[i]==t[i-1]:
            assert qa[i]==qa[i-1]
            continue
        if t[i]-anchor_t>.300+1e-12:anchor_t,anchor_q=t[i],qa[i]
        elif abs(qa[i]-anchor_q)>=.002:
            events.append((t[i],1 if qa[i]>anchor_q else -1));anchor_t,anchor_q=t[i],qa[i]
    expected=np.zeros(len(t))
    for i,(start,sign) in enumerate(events):
        end=min(start+.300,events[i+1][0]) if i+1<len(events) else start+.300
        for stamp,delta in ((start,sign*.06),(end,-sign*.06)):
            mask=t>=stamp;expected[mask]+=delta*(-np.expm1(-(t[mask]-stamp)/.030))
    permission_error=float(max(abs(expected-grant)));assert permission_error<1e-12
    # Reconstruct the zero-initialized K500/HF50/tau.5 shelf independently from
    # the common positions and captured origins, not the logged spring input.
    origins=[r['origin'] for r in summary['axes']]
    raw=(qa-origins[0])-(np.array(qb)-origins[1])
    previous=filtered=shaped=0.;reconstructed=[]
    for i in range(len(t)):
        dt=0. if i==0 else t[i]-t[i-1]
        if dt>0:
            k=dt;filtered=((1-k)*filtered+k*(raw[i]+previous))/(1+k)
            shaped=.1*raw[i]+.9*filtered;previous=raw[i]
        reconstructed.append(.64*np.tanh(500*shaped/.64))
    spring_error=float(max(abs(np.array(reconstructed)-spring)))
    assert spring_error<1e-9,spring_error
    # Logistic identity uses only independently reconstructed permission and
    # logged, separately verified force input; no controller helper is imported.
    x=np.maximum(0.,np.sign(expected)*spring)/.06
    expected_boost=expected*(1-2/(1+np.exp(2*x)))
    gate_error=float(max(abs(expected_boost-boost)));assert gate_error<1e-12
    assert max(abs(boost))<=.06 and np.all(abs(boost)<=abs(spring)+1e-12)
    assert np.all(boost*spring>=-1e-14)
    return dict(passed=True,rows_per_axis=len(a),events=len(events),permission_max_error=permission_error,
                spring_max_error_Nm=spring_error,boost_max_error_Nm=gate_error,
                source_files=[ref(path.with_name(path.name+'.'+suffix)) for suffix in
                    ('spring-gate.csv','power-control.csv','control.csv','ac-contact-summary.json')],
                script=ref(__file__))
