"""Check model-only oracle sampling, encoded RX, causal delivery and targets."""
import csv
import json
from pathlib import Path
import numpy as np
from slave_progress_replay import ref


def replay(path):
    path=Path(path)
    files={name:path.with_name(path.name+'.'+name+'.csv') for name in
           ('oracle-samples','oracle-controls','rx','events')}
    samples=list(csv.DictReader(files['oracle-samples'].open()))
    controls=list(csv.DictReader(files['oracle-controls'].open()))
    raw=list(csv.DictReader(files['rx'].open()))
    events=list(csv.DictReader(files['events'].open()))
    summary_path=path.with_name(path.name+'.ac-contact-summary.json')
    summary=json.loads(summary_path.read_text())
    finish=round(summary['finish_time']*32000)
    assert summary['protocol_complete'] and len(samples)==len(events)>=len(raw)>45000
    sample_map={(int(r['axis']),int(r['sequence'])):r for r in samples}
    assert len(sample_map)==len(samples)
    raw_keys={(int(r['axis']),int(r['sequence']))for r in raw}
    assert len(raw_keys)==len(raw)
    outside=[]
    for event in events:
        key=int(event['axis']),int(event['sequence']);s=sample_map[key]
        for a,b in (('sample_tick','device_sample_tick'),('receive_tick','feedback_delivery_tick'),
                    ('delivery_tick','application_delivery_tick')):
            assert int(s[a])==int(event[b])
        assert int(s['sample_tick'])<=finish
        if key not in raw_keys:
            assert int(s['receive_tick'])>finish
            outside.append(s)
    for row in raw:
        s=sample_map[int(row['axis']),int(row['sequence'])]
        for a,b in (('sample_tick','device_sample_tick'),('receive_tick','transport_receive_tick'),
                    ('delivery_tick','application_delivery_tick')):
            assert int(s[a])==int(row[b])
        frame=bytes.fromhex(row['feedback_hex']);code=(frame[3]<<4)|(frame[4]>>4)
        decoded=-50.+code*100./4095.;value=float(s['velocity'])
        assert np.isfinite(value) and -50.<=value<=50.
        assert abs(float(s['wire_velocity'])-decoded)<1e-12
        assert decoded-1e-12<=value<=min(50.,decoded+100./4095.)+1e-12
    reconstructed={};metrics=[]
    for axis in (1,2):
        selected=[r for r in controls if int(r['axis'])==axis]
        feedback=[r for r in raw if int(r['axis'])==axis]
        assert len(selected)>15000
        ticks=np.array([int(r['tick'])for r in selected])
        t=np.array([float(r['receive_time'])for r in selected])
        u=np.array([float(r['velocity'])for r in selected])
        y=np.array([float(r['filtered_velocity'])for r in selected])
        midpoint=np.array([float(r['midpoint_velocity'])for r in selected])
        delivery=np.array([int(r['application_delivery_tick'])for r in feedback])
        assert np.all(np.diff(delivery)>=0) and np.all(np.diff(t)>=0) and max(np.diff(t))<=.020+1e-12
        ix=np.searchsorted(delivery,ticks,side='right')-1;assert min(ix)>=0
        for i,row in enumerate(selected):
            packet=feedback[ix[i]];s=sample_map[axis,int(packet['sequence'])]
            assert int(row['sequence'])==int(packet['sequence'])
            assert round(t[i]*32000)==int(s['receive_tick'])
            assert u[i]==float(s['velocity'])
            assert abs(midpoint[i]-min(50.,float(s['wire_velocity'])+50./4095.))<1e-12
        # Sum independent discrete impulse responses. Contributions older than
        # 400ms are below exp(-50)*max|input| and cannot affect the 1e-12 check.
        expected=np.zeros(len(t));dt=np.diff(t,prepend=t[0]);injection=-np.expm1(-dt/.008)*u
        for j in range(1,len(t)):
            if injection[j]==0.:continue
            end=np.searchsorted(t,t[j]+.400,side='right')
            expected[j:end]+=injection[j]*np.exp(-(t[j:end]-t[j])/.008)
        error=float(max(abs(expected-y)));assert error<1e-12,error
        for tick,value in zip(ticks,expected):reconstructed[int(tick),axis]=value
        metrics.append(dict(axis=axis,rows=len(t),filter_max_error=error,
                            max_abs_quantization_midpoint_error=float(max(abs(u-midpoint)))))
    targets=0
    for row in events:
        axis=int(row['axis'])
        if axis not in (1,2):continue
        b=bytes.fromhex(row['command_hex'])
        if b[:7]==b'\xff'*7 or b==bytes((axis,0,0xcc,0,0,0,0,0)):continue
        kp=((b[3]&15)<<8)|b[4];kd=(b[5]<<4)|(b[6]>>4)
        assert kp==0 and kd in (0,778)
        if kd==0:continue
        tick=int(row['controller_tick']);peer=reconstructed[tick,3-axis]
        request=(.3/(.65+.3))*peer
        expected_code=int((request+50.)*4095./100.)
        actual=(b[2]<<4)|(b[3]>>4)
        assert actual==expected_code,(axis,tick,actual,expected_code)
        targets+=1
    assert targets>30000
    return dict(passed=True,generated_samples=len(samples),raw_samples=len(raw),
                unreceived_after_horizon=outside,finish_tick=finish,summary=ref(summary_path),
                axes=metrics,velocity_targets_checked=targets,
                files={k:ref(v)for k,v in files.items()},script=ref(__file__),
                scope='Model-only prequantized filtered/delayed reports carried by exact original packets; checks quantization interval, latest delivered sequence and unchanged8ms filter, plus emitted native velocity codes. Not hardware-accessible data or hardware admission.')
