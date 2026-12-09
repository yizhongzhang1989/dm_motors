"""Replay model-only prequantized report position, exact packets, delivery, spring and native targets."""
import csv
import json
from pathlib import Path
import numpy as np
from slave_progress_replay import ref


def replay(path):
    path=Path(path);names=('position-oracle-samples','position-oracle-delivery','position-oracle-spring','control','rx','events')
    files={n:path.with_name(path.name+'.'+n+'.csv')for n in names}
    samples=list(csv.DictReader(files['position-oracle-delivery'].open()))
    springs=list(csv.DictReader(files['position-oracle-spring'].open()))
    controls={round(float(r['time'])*32000):r for r in csv.DictReader(files['control'].open())}
    raw=list(csv.DictReader(files['rx'].open()));events=list(csv.DictReader(files['events'].open()))
    smp=path.with_name(path.name+'.ac-contact-summary.json');sm=json.loads(smp.read_text())
    case=json.loads((path.parent/'case.json').read_text());assert sm['protocol_complete'] and case['progress_assist_mode']==33
    assert sm['ordinary_k20_contact26']['spring_position_oracle_prequantized'] and not case['nearest_feedforward']
    finish=round(sm['finish_time']*32000);bin=25/65535.;series={};projection_error=0.;max_raw_change=0.
    reports=list(csv.DictReader(files['position-oracle-samples'].open()))
    reportmap={(int(v['axis']),int(v['sequence'])):v for v in reports}
    assert len(reportmap)==len(reports)==len(events)>=len(raw)>45000
    rawkeys={(int(v['axis']),int(v['sequence']))for v in raw};outside=[]
    for event in events:
        key=int(event['axis']),int(event['sequence']);report=reportmap[key]
        for a,b in (('sample_tick','device_sample_tick'),('receive_tick','feedback_delivery_tick'),('delivery_tick','application_delivery_tick')):
            assert int(report[a])==int(event[b])
        if key not in rawkeys:
            assert int(report['receive_tick'])>finish;outside.append(key)
    for packet in raw:
        report=reportmap[int(packet['axis']),int(packet['sequence'])]
        for a,b in (('sample_tick','device_sample_tick'),('receive_tick','transport_receive_tick'),('delivery_tick','application_delivery_tick')):
            assert int(report[a])==int(packet[b])
        b=bytes.fromhex(packet['feedback_hex']);native=-12.5+((b[1]<<8)|b[2])*bin
        value=float(report['position']);assert np.isfinite(value)
        assert abs(native-float(report['wire_position']))<1e-12
        assert native-1e-12<=value<=min(12.5,native+bin)+1e-12
    rawmap={(int(r['axis']),int(r['sequence'])):r for r in raw if int(r['axis'])in(1,2)and int(r['application_delivery_tick'])<=finish}
    assert len(rawmap)==len(samples)>30000
    for axis in(1,2):
        rows=[r for r in samples if int(r['axis'])==axis];time=[];delivery=[];estimated=[];vel=[]
        initial_offset=None;initial_residual=None;previous=None;previous_time=None;decoded_previous=None;unwrapped=None
        for row in rows:
            packet=rawmap[axis,int(row['sequence'])];b=bytes.fromhex(packet['feedback_hex'])
            native=-12.5+((b[1]<<8)|b[2])*bin
            midpoint=min(50.,-50.+((b[3]<<4)|(b[4]>>4))*100/4095.+50/4095.)
            now=float(row['receive_time']);position=float(row['raw_position']);output=float(row['estimated_position'])
            assert abs(midpoint-float(row['midpoint_velocity']))<1e-12
            assert round(now*32000)==int(packet['transport_receive_tick'])
            assert int(row['delivery_tick'])==int(packet['application_delivery_tick'])<=finish
            if initial_offset is None:
                initial_offset=position-native;unwrapped=native
            else:
                unwrapped+=((native-decoded_previous+12.5)%25)-12.5
                dt=now-previous_time;assert 0<dt<=.020+1e-12
            assert abs(position-(unwrapped+initial_offset))<1e-9
            report=reportmap[axis,int(row['sequence'])]
            residual=float(report['position'])-native
            if initial_residual is None:initial_residual=residual
            expected=position+residual-initial_residual
            error=abs(output-expected);projection_error=max(projection_error,error);assert error<1e-10
            assert abs(output-position)<=bin+1e-12;max_raw_change=max(max_raw_change,abs(output-position))
            time.append(now);delivery.append(int(row['delivery_tick']));estimated.append(expected);vel.append(midpoint)
            previous=expected;previous_time=now;decoded_previous=native
        series[axis]=dict(time=np.array(time),delivery=np.array(delivery),position=np.array(estimated),velocity=np.array(vel))
    ticks=np.array([int(r['tick'])for r in springs]);t=np.array([float(r['common_time'])for r in springs]);assert len(ticks)>15000 and np.all(np.diff(ticks)>0)
    aligned={};interpolation_error=0.
    for axis,col in((1,'estimated_a'),(2,'estimated_b')):
        z=series[axis];upper=np.searchsorted(z['time'],t);assert min(upper)>=0 and max(upper)<len(z['time'])
        lower=np.where(z['time'][upper]==t,upper,upper-1);assert min(lower)>=0
        assert np.all(z['delivery'][upper]<=ticks)and np.all(z['delivery'][lower]<=ticks)
        expected=np.interp(t,z['time'],z['position']);actual=np.array([float(r[col])for r in springs])
        error=float(max(abs(actual-expected)));interpolation_error=max(interpolation_error,error);assert error<1e-10
        aligned[axis]=actual
        for j,row in enumerate(springs):
            c=controls[ticks[j]];assert c['available']=='1' and float(c['common_time'])==t[j]
            assert float(row['raw_a'if axis==1 else'raw_b'])==float(c[f'position{axis}'])
    # Reconstruct the original8ms peer filter at each control time from latest
    # delivered raw-packet velocity. Position estimator must not affect it.
    expected_velocity={}
    for axis in(1,2):
        z=series[axis];ix=np.searchsorted(z['delivery'],ticks,side='right')-1;assert min(ix)>=0
        st=z['time'][ix];u=z['velocity'][ix];dt=np.diff(st,prepend=st[0]);assert min(dt)>=0 and max(dt)<=.020+1e-12
        injection=-np.expm1(-dt/.008)*u;value=np.zeros(len(ticks))
        for j in range(1,len(ticks)):
            if injection[j]==0:continue
            end=np.searchsorted(st,st[j]+.400,side='right');value[j:end]+=injection[j]*np.exp(-(st[j:end]-st[j])/.008)
        expected_velocity[axis]=value
    with path.open()as h:columns=h.readline().strip().split(',')
    fields=['time','filtered_v1','filtered_v2','bilateral_torque1','bilateral_torque2','control_position1','control_position2']
    trace=np.loadtxt(path,delimiter=',',skiprows=1,usecols=[columns.index(f)for f in fields])
    trace_ticks=np.rint(trace[:,0]*32000).astype(int);trace_map={tick:i for i,tick in enumerate(trace_ticks)}
    vi=np.array([trace_map[tick]for tick in ticks]);filter_error=0.
    for axis in(1,2):
        err=float(max(abs(trace[vi,axis]-expected_velocity[axis])));filter_error=max(filter_error,err);assert err<1e-12
        assert max(abs(trace[vi,axis+4]-aligned[axis]))<1e-12
    origins=[a['origin']for a in sm['axes']];error=(aligned[1]-origins[0])-(aligned[2]-origins[1])
    filtered=previous=shaped=0.;spring=[];k=case['stiffness'];ratio=case['spring_high_frequency_ratio'];tau=case['spring_transition_time']
    assert k in(20,500)and tau==.5 and ratio==(1.75 if k==20 else .1)
    for j in range(len(t)):
        dt=0. if j==0 else t[j]-t[j-1]
        if dt>0:
            a=dt/(2*tau);filtered=((1-a)*filtered+a*(error[j]+previous))/(1+a)
            shaped=ratio*error[j]+(1-ratio)*filtered;previous=error[j]
        spring.append(-.64*np.tanh(k*shaped/.64))
    lookup={tick:j for j,tick in enumerate(ticks)};checked=0;spring_error=0.;ff_residual=[]
    for event in events:
        axis=int(event['axis'])
        if axis not in(1,2):continue
        b=bytes.fromhex(event['command_hex'])
        if b[:7]==b'\xff'*7 or b==bytes((axis,0,0xcc,0,0,0,0,0)):continue
        kp=((b[3]&15)<<8)|b[4];kd=(b[5]<<4)|(b[6]>>4);assert kp==0 and kd in(0,778)
        if kd==0:continue
        j=lookup[int(event['controller_tick'])];applied=trace[trace_map[int(event['device_sample_tick'])],axis+2]
        expected=spring[j]*(1 if axis==1 else -1);err=abs(applied-expected);spring_error=max(spring_error,err);assert err<1e-9
        # Use verified logged filter values and verified applied spring for exact
        # codec comparison; separate reconstruction above bounds FP roundoff.
        desired=.3/(.65+.3)*trace[vi[j],3-axis];vcode=int((desired+50)*4095/100)
        assert ((b[2]<<4)|(b[3]>>4))==vcode
        encoded_v=-50+vcode*100/4095.;request=applied+(778*5/4095.)*(desired-encoded_v)
        ffcode=((b[6]&15)<<8)|b[7];assert ffcode==int((request+10)*4095/20),(axis,j,ffcode,request)
        residual=(-10+ffcode*20/4095.)-request;assert -20/4095.-1e-12<=residual<=1e-12;ff_residual.append(residual);checked+=1
    assert checked>30000
    return dict(passed=True,K=k,sample_rows=len(samples),control_rows=len(springs),emitted_targets_checked=checked,
                oracle_position_max_error=projection_error,generated_reports=len(reports),unreceived_after_horizon=outside,interpolation_max_error=interpolation_error,
                maximum_change_from_raw=max_raw_change,velocity_filter_max_error=filter_error,spring_max_error=spring_error,
                ff_residual_min=min(ff_residual),ff_residual_max=max(ff_residual),files={n:ref(p)for n,p in files.items()},
                trace=ref(path),summary=ref(smp),script=ref(__file__),scope='Model-only prequantized report position tied to exact generated and received packets; first residual normalization, causal delivered history and common-time interpolation independently reconstructed; raw8ms peer filter, zero-start spring and all native codes checked. Not hardware-accessible signal or physical calibration or hardware admission.')
