"""Independent saved-data reconstruction of fixed mode31 and emitted codec.

Uses original RX and synchronized position records, not controller helper code.
Nearest residual is relative to the unshifted native FF request. It is not
calibrated physical torque, zero-mean error or a passivity certificate.
"""
import csv
import json
from pathlib import Path
import numpy as np
from slave_progress_replay import ref


def replay(path):
    path=Path(path)
    files={n:path.with_name(path.name+'.'+n+'.csv')for n in('nearest-ff','control','rx','events')}
    rows=list(csv.DictReader(files['nearest-ff'].open()))
    control={round(float(r['time'])*32000):r for r in csv.DictReader(files['control'].open())}
    raw=list(csv.DictReader(files['rx'].open()))
    events=list(csv.DictReader(files['events'].open()))
    smp=path.with_name(path.name+'.ac-contact-summary.json');sm=json.loads(smp.read_text())
    case=json.loads((path.parent/'case.json').read_text());k=case['stiffness'];ratio=case['spring_high_frequency_ratio']
    assert sm['protocol_complete'] and case['progress_assist_mode']==31 and case['nearest_feedforward']
    assert k in(20,500)and ratio==(1.75 if k==20 else .1)and case['spring_transition_time']==.5
    rr={axis:[r for r in rows if int(r['axis'])==axis]for axis in(1,2)}
    assert len(rr[1])==len(rr[2])>15000
    ticks=np.array([int(r['tick'])for r in rr[1]])
    assert np.all(np.diff(ticks)>0)and np.array_equal(ticks,[int(r['tick'])for r in rr[2]])
    t=np.array([float(control[tick]['common_time'])for tick in ticks]);assert np.all(np.diff(t)>=0)
    positions=np.array([[float(control[tick][f'position{a}'])for a in(1,2)]for tick in ticks])
    origins=np.array([sm['axes'][a-1]['origin']for a in(1,2)])
    error=(positions[:,0]-origins[0])-(positions[:,1]-origins[1]);filtered=previous=shaped=0.;spring=[]
    # Independent scalar Tustin low-pass from zero initial memory.
    for j in range(len(t)):
        dt=0. if j==0 else t[j]-t[j-1]
        assert 0<=dt<=.020+1e-12 and control[ticks[j]]['available']=='1'
        if dt>0:
            a=dt/(2*.5);filtered=((1-a)*filtered+a*(error[j]+previous))/(1+a)
            shaped=ratio*error[j]+(1-ratio)*filtered;previous=error[j]
        spring.append(-.64*np.tanh(k*shaped/.64))
    spring=np.array(spring);reconstructed={};filter_metrics=[]
    for axis in(1,2):
        feedback=[r for r in raw if int(r['axis'])==axis]
        delivery=np.array([int(r['application_delivery_tick'])for r in feedback]);assert np.all(np.diff(delivery)>=0)
        ix=np.searchsorted(delivery,ticks,side='right')-1;assert min(ix)>=0
        sample_t=[];mid=[]
        for j,row in enumerate(rr[axis]):
            packet=feedback[ix[j]];b=bytes.fromhex(packet['feedback_hex']);code=(b[3]<<4)|(b[4]>>4)
            vel=-50+100*code/4095.;stamp=int(packet['transport_receive_tick'])/32000.
            assert abs(float(row['reported_v'])-vel)<1e-12
            assert abs(float(control[ticks[j]][f'latest_time{axis}'])-stamp)<1e-12
            sample_t.append(stamp);mid.append(min(50.,vel+50/4095.))
        sample_t=np.array(sample_t);mid=np.array(mid);dt=np.diff(sample_t,prepend=sample_t[0])
        assert min(dt)>=0 and max(dt)<=.020+1e-12
        injection=-np.expm1(-dt/.008)*mid;value=np.zeros(len(ticks))
        for j in range(1,len(ticks)):
            if injection[j]==0:continue
            end=np.searchsorted(sample_t,sample_t[j]+.400,side='right')
            value[j:end]+=injection[j]*np.exp(-(sample_t[j:end]-sample_t[j])/.008)
        reconstructed[axis]=value
        filter_metrics.append(dict(axis=axis,input_rows=len(sample_t)))
    records={};max_errors={x:0. for x in('spring','velocity_reference','quantization_compensation','unshifted_ff','shifted_ff','native_estimate')}
    residuals=[]
    for axis in(1,2):
        for j,row in enumerate(rr[axis]):
            assert float(row['native_direction'])==1
            desired=.3/(.65+.3)*reconstructed[3-axis][j]
            encoded_v=-50+int((desired+50)*4095/100)*100/4095.
            kd=778*5/4095.;f=spring[j]*(1 if axis==1 else -1)
            compensation=kd*(desired-encoded_v);unshifted=f+compensation;shifted=unshifted+10/4095.
            for key,column,expected in [('spring','spring',f),('velocity_reference','desired_v',desired),('quantization_compensation','quantization',compensation),('unshifted_ff','unshifted_ff',unshifted),('shifted_ff','shifted_ff',shifted)]:
                err=abs(float(row[column])-expected);max_errors[key]=max(max_errors[key],err)
                assert err<(1e-9 if key in('spring','unshifted_ff','shifted_ff')else 1e-12),(key,axis,j,err)
            assert abs(float(row['encoded_v'])-encoded_v)<1e-12 and abs(float(row['encoded_kd'])-kd)<1e-12
            estimate=kd*(encoded_v-float(row['reported_v']))+float(row['encoded_ff'])
            err=abs(estimate-float(row['estimated_torque']));max_errors['native_estimate']=max(max_errors['native_estimate'],err);assert err<1e-12
            # Check original codec against its exact logged shifted input as well
            # as against the independently reconstructed unshifted request.
            code=int((float(row['shifted_ff'])+10)*4095/20)
            assert abs(float(row['encoded_ff'])-(-10+code*20/4095))<1e-12
            residual=float(row['encoded_ff'])-float(row['unshifted_ff']);assert abs(residual)<=10/4095.+2e-12
            assert abs(float(row['encoded_ff'])-unshifted)<=10/4095.+1e-9
            residuals.append(residual);records[int(row['tick']),axis]=(int((desired+50)*4095/100),code)
    count=0
    for event in events:
        axis=int(event['axis'])
        if axis not in(1,2):continue
        b=bytes.fromhex(event['command_hex'])
        if b[:7]==b'\xff'*7 or b==bytes((axis,0,0xcc,0,0,0,0,0)):continue
        kp=((b[3]&15)<<8)|b[4];kd=(b[5]<<4)|(b[6]>>4);assert kp==0 and kd in(0,778)
        if kd==0:continue
        expected=records[int(event['controller_tick']),axis]
        actual=((b[2]<<4)|(b[3]>>4),((b[6]&15)<<8)|b[7]);assert actual==expected,(axis,event['controller_tick'],actual,expected)
        count+=1
    assert count>30000
    return dict(passed=True,K=k,rows_per_axis=len(ticks),emitted_targets_checked=count,max_errors=max_errors,
                nearest_native_residual_min=float(min(residuals)),nearest_native_residual_max=float(max(residuals)),
                nearest_native_residual_mean=float(np.mean(residuals)),files={n:ref(p)for n,p in files.items()},
                summary=ref(smp),script=ref(__file__),scope='Exact original packet timing/filter and zero-start shelf reconstruction; half-bin request shift and emitted V/D/FF checked with original full native estimate. Residual relative to unshifted request, not a physical torque or passivity claim.')
