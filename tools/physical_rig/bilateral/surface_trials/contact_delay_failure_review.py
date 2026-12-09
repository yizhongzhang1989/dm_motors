"""Saved-only raw review of the expected 3ms model deadline abort."""
import argparse
import json
from pathlib import Path

from contact_model_audit import csvrows, feedback, target, is_query, ZERO, FD, DT, HZ
from measure import ref


def review(case):
    case=Path(case)
    summary=json.loads((case/'trace.csv.ac-contact-summary.json').read_text())
    assert summary['moving_dispatch_delay_ms']==3
    assert summary['protocol_complete'] is False and summary['stop_confirmed'] is True
    assert summary['guard_reason']=='moving_contact_zero_observation_deadline'
    rows=csvrows(case/'trace.csv.events.csv');rx=csvrows(case/'trace.csv.rx.csv')
    probes=csvrows(case/'trace.csv.probe.csv')
    commands={(int(r['axis']),int(r['sequence'])):r for r in rows}
    received={(int(r['axis']),int(r['sequence'])):r for r in rx}
    assert len(commands)==len(rows) and len(received)==len(rx)
    assert received.keys()<=commands.keys()
    event=round(summary['moving_contact']['event']['host_time']*HZ)
    stop=round(summary['stop_requested_time']*HZ)
    assert stop==event+129==round(summary['guard_time']*HZ)
    for name,tick in [('moving_contact_release',event),('C_source_neutral_requested',event+96),
                      ('moving_contact_zero_observation_deadline',stop),('stop_requested',stop)]:
        selected=[r for r in probes if r['event']==name]
        assert len(selected)==1 and round(float(selected[0]['time'])*HZ)==tick
    zeros=[r for r in rows if r['axis']=='3' and r['command_hex']==ZERO and int(r['send_tick'])>=3200]
    assert zeros and int(zeros[0]['send_tick'])==event+96
    assert int(zeros[0]['device_sample_tick'])==event+128
    assert int(zeros[0]['application_delivery_tick'])==event+160>stop
    fd={}
    for axis in (1,2,3):
        lane=[r for r in rows if int(r['axis'])==axis and r['command_hex']==FD]
        assert len(lane)==1
        r=fd[axis]=lane[0]
        assert int(r['send_tick'])==stop and int(r['device_sample_tick'])==stop+32
        assert int(r['application_delivery_tick'])==stop+64 and feedback(r['feedback_hex'])[1]==0
        assert all(is_query(r['command_hex'],axis) for r in rows
                   if int(r['axis'])==axis and int(r['send_tick'])>stop)
    assert all(r['command_hex']==ZERO for r in rows if r['axis']=='3' and
               event+96<=int(r['send_tick'])<stop)
    last={};applied={a:(0.,0.,0.,0.,0.) for a in (1,2,3)}
    peaks={a:dict(speed=0.,torque=0.,native=0.) for a in (1,2,3)}
    finish=max(int(r['application_delivery_tick']) for r in rx)
    tail=stop+64
    protocol_finish=round(summary['finish_time']*HZ)
    assert protocol_finish-tail==2*HZ and 0<=protocol_finish-finish<HZ/50
    for r in rx:
        axis,seq=int(r['axis']),int(r['sequence']);e=commands[axis,seq]
        assert r['feedback_hex']==e['feedback_hex']
        sampled=int(r['device_sample_tick']);got=int(r['transport_receive_tick'])
        assert sampled==int(e['send_tick'])+32==int(e['device_sample_tick'])
        assert got==sampled+32==int(r['application_delivery_tick'])==int(e['application_delivery_tick'])
        count=int(r['bus_feedback_count'])
        if axis in last:
            previous=last[axis]
            assert seq==previous[0]+1 and count==previous[1]+1 and 0<=got-previous[2]<HZ/50
        last[axis]=(seq,count,got)
        aid,status,q,v,torque=feedback(r['feedback_hex'])
        assert aid==axis and status in (0,1)
        command=e['command_hex']
        if command==FD:applied[axis]=(0.,0.,0.,0.,0.)
        elif not command.startswith('ffffffffffffff') and not is_query(command,axis):
            applied[axis]=target(command)
        p,vd,kp,kd,ff=applied[axis]
        native=kp*(p-q)+kd*(vd-v)+ff if status==1 else 0.
        assert abs(v)<=.5 and abs(torque)<=.8 and abs(native)<=.8
        if got>=tail:assert status==0
        for k,val in dict(speed=abs(v),torque=abs(torque),native=abs(native)).items():
            peaks[axis][k]=max(peaks[axis][k],val)
    assert all(0<=finish-r[2]<HZ/50 for r in last.values())
    pending=[r for k,r in commands.items() if k not in received]
    assert len(pending)<=3
    for r in pending:
        assert is_query(r['command_hex'],int(r['axis'])) and feedback(r['feedback_hex'])[1]==0
        assert int(r['device_sample_tick'])<=finish<int(r['application_delivery_tick'])<=finish+32
    return dict(expected_failure_confirmed=True,event=event*DT,source_neutral=(event+96)*DT,
        first_zero_applied=(event+128)*DT,first_zero_feedback=(event+160)*DT,
        stop_fence=stop*DT,ABC_FD_applied=(stop+32)*DT,ABC_FD_feedback=tail*DT,
        disabled_tail_s=(protocol_finish-tail)*DT,last_raw_tail_span_s=(finish-tail)*DT,
        raw_span_at_least_two_seconds=finish-tail>=2*HZ,
        final_raw_age_s=(protocol_finish-finish)*DT,raw_packets=len(rx),peaks=peaks,
        sources={n:ref(case/n) for n in ['trace.csv.events.csv','trace.csv.rx.csv',
            'trace.csv.probe.csv','trace.csv.ac-contact-summary.json']},review=ref(__file__),
        hardware_admission=False,scope='Expected model abort and raw stop evidence; no stability success or actual CAN admission.')


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('case',type=Path);p.add_argument('output',type=Path)
    args=p.parse_args();result=review(args.case)
    text=json.dumps(result,indent=2,allow_nan=False)
    with args.output.open('x') as f:f.write(text+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('sources','peaks')},indent=2))
