"""Independent position-maxwell state, accepted timing, raw velocity and native target replay."""
import csv
import json
from pathlib import Path
import numpy as np
from slave_progress_replay import ref


def replay(path):
    path=Path(path);files={n:path.with_name(path.name+'.'+n+'.csv')for n in ('position-maxwell','control','rx','events')}
    states=list(csv.DictReader(files['position-maxwell'].open()))
    controls={round(float(v['time'])*32000):v for v in csv.DictReader(files['control'].open())}
    raw=list(csv.DictReader(files['rx'].open()));events=list(csv.DictReader(files['events'].open()))
    smp=path.with_name(path.name+'.ac-contact-summary.json');sm=json.loads(smp.read_text());case=json.loads((path.parent/'case.json').read_text())
    assert case['progress_assist_mode']==36 and case['stiffness']in(20,500) and sm['protocol_complete']
    cfg=sm['ordinary_k20_contact26'];assert cfg['spring_position_maxwell'] and cfg['spring_base_memory_time']==.5
    assert cfg['spring_position_maxwell_time']==.04 and cfg['spring_position_maxwell_stiffness']==30
    k=case['stiffness'];ratio=35/20 if k==20 else .1
    assert case['spring_high_frequency_ratio']==ratio and case['spring_transition_time']==.5 and not case['nearest_feedforward']
    ticks=np.array([int(v['tick'])for v in states]);t=np.array([float(v['common_time'])for v in states])
    assert len(states)>15000 and np.all(np.diff(ticks)>0) and min(np.diff(t))>=0 and max(np.diff(t))<=.020+1e-12
    origins=[a['origin']for a in sm['axes']];error=[];position=[];reference_difference_error=0.
    for v in states:
        c=controls[int(v['tick'])];assert c['available']=='1' and c['common_time']==v['common_time']
        qa,qb=float(c['position1']),float(c['position2'])
        assert qa==float(v['position_a']) and qb==float(v['position_b'])
        direct=(qa-origins[0])-(qb-origins[1])
        selected=(qa-float(v['desired_a']))-(qb-float(v['desired_b']))
        reference_difference_error=max(reference_difference_error,abs(direct-selected));assert abs(direct-selected)<1e-12
        error.append(selected);position.append([qa,qb])
    first=second=previous=0.;spring=[];state_error=np.zeros(3)
    for j,v in enumerate(states):
        if j==0:shaped=0.
        else:
            dt=t[j]-t[j-1]
            if dt>0:
                # Solve each trapezoidal state equation, without importing the
                # helper or accepting its saved first/second state as input.
                slow_rate=2*.5/dt;fast_rate=2*.04/dt
                next_first=((slow_rate-1)*first+error[j]+previous)/(slow_rate+1)
                next_second=((fast_rate-1)*second+error[j]+previous)/(fast_rate+1)
                first,second=next_first,next_second;previous=error[j]
                shaped=ratio*error[j]+(1-ratio)*first+(30/k)*(error[j]-second)
            else:assert error[j]==error[j-1]
        found=[float(v[name])for name in ('first','second','shaped')]
        state_error=np.maximum(state_error,np.abs(np.array([first,second,shaped])-found))
        spring.append(-.64*np.tanh(k*shaped/.64))
    assert max(state_error)<1e-10
    expected_velocity={};filter_error=0.
    for axis in (1,2):
        feedback=[v for v in raw if int(v['axis'])==axis]
        delivery=np.array([int(v['application_delivery_tick'])for v in feedback])
        receive=np.array([int(v['transport_receive_tick'])/32000. for v in feedback])
        u=[]
        for v in feedback:
            b=bytes.fromhex(v['feedback_hex']);u.append(min(50.,-50.+((b[3]<<4)|(b[4]>>4))*100/4095.+50/4095.))
        ix=np.searchsorted(delivery,ticks,side='right')-1;assert min(ix)>=0
        st=receive[ix];value=np.array(u)[ix];dt=np.diff(st,prepend=st[0])
        assert min(dt)>=0 and max(dt)<=.020+1e-12
        injection=-np.expm1(-dt/.008)*value;expected=np.zeros(len(ticks))
        for j in range(1,len(ticks)):
            if injection[j]==0:continue
            end=np.searchsorted(st,st[j]+.400,side='right')
            expected[j:end]+=injection[j]*np.exp(-(st[j:end]-st[j])/.008)
        expected_velocity[axis]=expected
    with path.open()as h:columns=h.readline().strip().split(',')
    fields=['time','filtered_v1','filtered_v2','bilateral_torque1','bilateral_torque2','control_position1','control_position2']
    trace=np.loadtxt(path,delimiter=',',skiprows=1,usecols=[columns.index(f)for f in fields])
    trace_map={int(round(v[0]*32000)):i for i,v in enumerate(trace)};vi=np.array([trace_map[tick]for tick in ticks])
    for axis in (1,2):
        filter_error=max(filter_error,float(max(abs(trace[vi,axis]-expected_velocity[axis]))))
        assert max(abs(trace[vi,axis+4]-np.array(position)[:,axis-1]))<1e-12
    assert filter_error<1e-12
    lookup={tick:j for j,tick in enumerate(ticks)};checked=0;spring_error=0.;residual=[]
    for v in events:
        axis=int(v['axis'])
        if axis not in (1,2):continue
        b=bytes.fromhex(v['command_hex'])
        if b[:7]==b'\xff'*7 or b==bytes((axis,0,0xcc,0,0,0,0,0)):continue
        kp=((b[3]&15)<<8)|b[4];kd=(b[5]<<4)|(b[6]>>4);assert kp==0 and kd in (0,778)
        if kd==0:continue
        j=lookup[int(v['controller_tick'])];applied=trace[trace_map[int(v['device_sample_tick'])],axis+2]
        spring_error=max(spring_error,abs(applied-spring[j]*(1 if axis==1 else -1)));assert spring_error<1e-9
        desired=.3/.95*trace[vi[j],3-axis];vcode=int((desired+50)*4095/100)
        assert ((b[2]<<4)|(b[3]>>4))==vcode
        vd=-50.+vcode*100/4095.;request=applied+(778*5/4095.)*(desired-vd)
        ffcode=((b[6]&15)<<8)|b[7];assert ffcode==int((request+10)*4095/20)
        delta=-10.+ffcode*20/4095.-request;assert -20/4095.-1e-12<=delta<=1e-12
        residual.append(delta);checked+=1
    assert checked>30000
    return dict(passed=True,K=k,control_rows=len(states),emitted_targets_checked=checked,
        state_max_errors=state_error.tolist(),reference_difference_max_error=reference_difference_error,
        velocity_filter_max_error=filter_error,spring_max_error=spring_error,
        ff_residual_min=min(residual),ff_residual_max=max(residual),files={n:ref(v)for n,v in files.items()},
        trace=ref(path),summary=ref(smp),script=ref(__file__),
        scope='Accepted raw common-time positions, original .5slow state plus30Nm/rad/.04position-Maxwell relaxation state; effective HF65/80 and shaped output reconstructed; raw-packet8ms peer filters and all P0/KD778/native velocity/FF codes checked. No assistance, new hardware measurement or passivity/admission claim.')
