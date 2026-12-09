"""Supplemental protected-interval audit; original whole-recording failure retained."""
from ac_startup_gap_scope import startup_gaps
import argparse
from bisect import bisect_right
import hashlib
import json
from pathlib import Path


def ref(path):
    p=Path(path).resolve()
    return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def rows(path):
    with Path(path).open() as stream:return [json.loads(line)for line in stream]


def mit(raw):
    b=bytes.fromhex(raw)
    codes=(b[0]<<8|b[1],b[2]<<4|b[3]>>4,(b[3]&15)<<8|b[4],b[5]<<4|b[6]>>4,(b[6]&15)<<8|b[7])
    p,v,k,d,t=codes
    return codes,(-12.5+p*25/65535,-50+v*100/4095,k*500/4095,d*5/4095,-10+t*20/4095)


def audit(trial,config,output,raw_observer=None,capture_path=None,failed_audit=None):
    trial=Path(trial);data=trial/'data';c=json.loads(Path(config).read_text())
    parent=json.loads((trial/'RESULT.json').read_text());monitor=json.loads((trial/'monitor-result.json').read_text())
    recorder=json.loads((data/'recorder-result.json').read_text())
    capture=json.loads(Path(capture_path).read_text());failure=json.loads(Path(failed_audit).read_text())
    assert capture['passed'] and capture['full_interval_required'] and capture['feedback']==ref(data/'feedback.jsonl')
    assert failure['child_exit_confirmed'] and failure['returncode']==1 and 'Recorded typed count gap' in failure['stderr']
    for role,report in (('parent',parent),('monitor',monitor)):
        name='RESULT.json'if role=='parent'else'monitor-result.json'
        assert capture['roles'][role]['report']==ref(trial/name) and capture['roles'][role]['full'] is not None
    enable=min(parent['proof']['a']['enable'],parent['proof']['c']['enable_fence'])
    initial_gaps={}
    raw_sources=None
    if raw_observer is None:
        assert not recorder.get('external_wire_capture'), 'Independent observer capture must be explicitly selected'
        wire=rows(data/'wire.jsonl')
    else:
        assert raw_observer in ('parent','monitor') and recorder.get('external_wire_capture')
        from ac_raw_capture_audit import observer_wire
        wire,captures=observer_wire(parent if raw_observer=='parent'else monitor)
        raw_sources=dict(observer=raw_observer,captures=captures,
            decoder=ref(Path(__file__).with_name('ac_raw_capture.py')),
            capture_audit=ref(Path(__file__).with_name('ac_raw_capture_audit.py')))
    feedback=rows(data/'feedback.jsonl');native=rows(data/'observations.jsonl')
    targets=rows(data/'targets.jsonl')
    issues=[];checks={};raw={};tx={a:[]for a in (1,2,3)};fds={a:[]for a in tx};fcs={a:[]for a in tx}
    for r in wire:
        b=bytes.fromhex(r['data_hex']);a=r['can_id'];t=r['received_steady']*1e-9
        if r['kind']=='TX' and a in tx:
            if r['length']!=8 or any(r[k]for k in ('fd','error','extended','rtr')):issues.append('Malformed selected TX');continue
            if b==b'\xff'*7+b'\xfd':fds[a].append(t)
            elif b==b'\xff'*7+b'\xfc':fcs[a].append(t)
            else:tx[a].append((t,*mit(r['data_hex'])))
        if r['kind']=='RX' and a==0 and len(b)==8 and (b[0]&15)in tx and not(b[1]==0 and b[2]in(0x33,0x55,0xaa)):
            axis=b[0]&15;p=b[1]<<8|b[2];v=b[3]<<4|b[4]>>4;tq=(b[4]&15)<<8|b[5]
            raw[(axis,r['received_steady'])]=dict(time=t,status=b[0]>>4,native_position=-12.5+p*25/65535,
                velocity=-50+v*100/4095,torque=-10+tq*20/4095,mos_temperature=b[6],rotor_temperature=b[7])
    assert not tx[2] and not fcs[2], 'B received MIT/ENABLE'
    for a in tx:
        assert fds[a], 'No physical FD'
        assert not any(t>fds[a][0]for t,_,_ in tx[a]),'MIT after first physical FD'
        assert not any(t>fds[a][0]for t in fcs[a]),'ENABLE after first physical FD'
    assert len(fcs[1])==len(fcs[3])==1
    start=parent['proof']['a']['start'];end=parent['proof']['emergency']
    if end is None:end=parent['proof']['a']['fd_wire']
    per_axis={};matched={};first_off={}
    for a in tx:
        samples=sorted((r for r in feedback if r['axis']==a),key=lambda r:r['receive_time'])
        times=[r[0]for r in tx[a]];pairs=[];native_peak=0.;active=[];unmatched=[]
        raw_times=[ns for axis,ns in raw if axis==a]
        for index,r in enumerate(samples):
            ns=round(r['receive_time']*1e9)
            match=next((raw[(a,ns+delta)]for delta in (0,-1,1)if(a,ns+delta)in raw),None)
            if match is None:
                assert ns<min(raw_times) or ns>max(raw_times),'Unmatched feedback inside raw recording window'
                unmatched.append(dict(index=index,receive_time=r['receive_time']))
                continue
            assert all(abs(match[k]-r[k])<=1e-9 for k in ('native_position','velocity','torque'))
            assert all(match[k]==r[k]for k in ('mos_temperature','rotor_temperature'))
            pairs.append((r,match))
            if match['status']==0 and r['receive_time']>=fds[a][0] and not r['target_active']:
                first_off.setdefault(a,r['receive_time'])
            if start<=r['receive_time']<=end:
                active.append(r)
                i=bisect_right(times,r['receive_time'])-1
                if match['status']==1:
                    assert i>=0
                    assert r['receive_time']-times[i]<.020
                    _,codes,d=tx[a][i]
                    value=d[2]*(d[0]-r['native_position'])+d[3]*(d[1]-r['velocity'])+d[4]
                    native_peak=max(native_peak,abs(value))
                    assert abs(value)<=.8+1e-9
                assert abs(r['velocity'])<=.5 and abs(r['torque'])<=.8
                assert abs(r['position']-c['origins'][str(a)])<=.20
        # DDS subscriptions become visible independently. Count neither a fixed
        # number of startup samples nor samples beyond the recorder's final raw
        # frame as covered evidence. All active motion and both stop tails must
        # lie inside the independently recorded raw interval.
        protected_end=max(parent['proof']['off']['tail_finished'],monitor['proof']['off']['tail_finished'])
        assert min(raw_times)*1e-9 < start and max(raw_times)*1e-9 >= protected_end
        assert all(not start<=r['receive_time']<=protected_end for r in unmatched), 'Unmatched protected feedback'
        initial_gaps[str(a)]=startup_gaps(samples,enable)
        for gap in initial_gaps[str(a)]:
            nearby=[raw[(a,ns)]for axis,ns in raw if axis==a and gap['before']-1e-8<=raw[(a,ns)]['time']<=gap['after']+1e-8]
            assert nearby and all(r['status']==0 for r in nearby)
        # Every sample from enable onward, including all requested scoring
        # windows and both original stop tails, remains fully count-contiguous.
        if a==2:assert all(rr['status']==0 for _,rr in pairs)
        per_axis[str(a)]=dict(samples=len(samples),raw_typed_pairs=len(pairs),matched_fraction=len(pairs)/len(samples),
            unmatched_recording_boundary=unmatched,
            active_samples=len(active),native_effort_peak=native_peak,
            active_speed_peak=max(abs(r['velocity'])for r in active),
            active_measured_torque_peak=max(abs(r['torque'])for r in active),
            active_position_min=min(r['position']for r in active),active_position_max=max(r['position']for r in active),
            first_off=first_off[a],first_fd=fds[a][0],fd_count=len(fds[a]),enable_count=len(fcs[a]))
        matched[a]=pairs
    tails={}
    for name,d in [('parent',parent),('monitor',monitor)]:
        o=d['proof']['off'];lo,hi=o['tail_started'],o['tail_finished']
        assert o['failure']is None and hi-lo>=2.
        for a,pairs in matched.items():
            pair_times=[r['receive_time']for r,_ in pairs]
            begin=max(0,bisect_right(pair_times,lo)-1)
            finish=min(len(pairs),bisect_right(pair_times,hi)+1)
            selected=pairs[begin:finish]
            assert selected[0][0]['receive_time']<=lo and selected[-1][0]['receive_time']>=hi-.020
            assert all(rr['status']==0 and not r['target_active']for r,rr in selected)
            assert max(y[0]['receive_time']-x[0]['receive_time']for x,y in zip(selected,selected[1:]))<.020
        tails[name]=dict(begin=lo,end=hi,duration=hi-lo,raw_and_typed_qualified=True)
    assert recorder['success']
    expected_issues={f'axis {a}: raw feedback counter gaps/replay/reset'for a,gaps in initial_gaps.items()if gaps}
    assert set(recorder['quality_issues'])==expected_issues
    assert recorder['qualified']==(not expected_issues)
    for a,gaps in initial_gaps.items():
        counter=recorder['feedback_evidence'][a]['counter']['feedback_count']
        assert counter['backwards']==counter['duplicates']==0 and counter['missing']==sum(g['missing']for g in gaps)
    for a,label in [(1,'A'),(3,'C')]:
        source=c['a_source']if a==1 else c['c_source']
        selected=[r for r in targets if r['axis']==a and r['client_id']==source]
        summary=json.loads((trial/(label+'-summary.json')).read_text())['axes'][str(a)]
        expected=sum(summary[k]for k in ('probe_count','arm_commands','plan_commands'))
        assert [r['sequence']for r in selected]==list(range(1,expected+1))
        checks[label+'_targets']=expected
    native_summary={}
    for a in (1,3):
        nr=[r for r in native if r['axis']==a];valid=[r for r in nr if r['valid']]
        gaps=[(y['rx_steady']-x['rx_steady'])*1e-9 for x,y in zip(valid,valid[1:])]
        native_summary[str(a)]=dict(valid=len(valid),invalid=len(nr)-len(valid),max_valid_RX_gap=max(gaps),
            native_first=valid[0]['native_position'],native_last=valid[-1]['native_position'],
            missed_slots_increase=nr[-1]['missed_slots']-nr[0]['missed_slots'])
    submissions=[]
    path=data/'optional_submissions.jsonl'
    if path.exists():
        published=rows(path)
        for r in native:
            if not r['tx_steady']:continue
            candidates=[x for x in published if x['priority']==3 and not x['active']
                and x['frame']['can_id']==2047 and x['frame']['data']==[r['axis'],0,51,80,0,0,0,0]
                and r['requested_steady']<=x['sent_steady']<=r['tx_steady']]
            assert len(candidates)==1,'Native submission/TX association missing or ambiguous'
            x=candidates[0]
            assert x['epoch']==r['bus_epoch']
            submissions.append(dict(axis=r['axis'],observation_id=r['observation_id'],valid=r['valid'],
                request=r['requested_steady'],submission=x['sent_steady'],tx=r['tx_steady'],rx=r['rx_steady'],
                complete=r['completed_steady'],token=x['token'],sequence=x['sequence'],
                request_to_submission_ms=(x['sent_steady']-r['requested_steady'])*1e-6,
                submission_to_TX_ms=(r['tx_steady']-x['sent_steady'])*1e-6))
    protocol=None
    if parent['completed']:
        assert monitor['success'] and parent['proof']['failure'] is None
        pc=parent['proof']['c'];mc=monitor['proof']['c']
        zero=pc['first_raw_zero'];endpoint=pc['plan_started']+26.
        actual_zero=[t for t,codes,_ in tx[3]if codes==(32767,2047,0,0,2047) and t>=endpoint]
        assert actual_zero and abs(actual_zero[0]-zero)<2e-9 and mc['first_raw_zero']==zero
        assert 0<=zero-endpoint<=.004 and .1<=fds[3][0]-zero and fds[3][0]-endpoint<=.190
        assert fds[1][0]-first_off[3]>=5.
        assert all(codes==(32767,2047,0,819,2050)for t,codes,_ in tx[1]if first_off[3]<=t<fds[1][0])
        assert all(v['proof']['c']['native80']['qualified']for v in (parent,monitor))
        protocol=dict(C_endpoint=endpoint,first_C_zero=zero,C_fd=fds[3][0],C_off=first_off[3],A_fd=fds[1][0],
                      C_zero_latency_s=zero-endpoint,C_zero_hold_s=fds[3][0]-zero,
                      A_damping_after_C_off_s=fds[1][0]-first_off[3],moving_release_not_yet_analyzed=True)
    fail=parent['proof']['failure_evidence'];clock=fail['observed'] if fail else None
    pending=[]
    if clock is not None:
        for r in native:
            if not r['valid'] and r['rx_steady'] and r['requested_steady']*1e-9<clock<r['completed_steady']*1e-9:
                preceding=[x for x in native if x['axis']==r['axis'] and x['valid'] and x['rx_steady']<r['rx_steady']]
                rxrow=next((x for x in wire if x['kind']=='RX' and x['received_steady']==r['rx_steady']),None)
                pending.append(dict(observation=r,request_to_tx_s=(r['tx_steady']-r['requested_steady'])*1e-9,
                    rx_gap_from_previous_s=(r['rx_steady']-preceding[-1]['rx_steady'])*1e-9,
                    typed_complete_minus_rx_s=(r['completed_steady']-r['rx_steady'])*1e-9,
                    fault_minus_rx_s=clock-r['rx_steady']*1e-9,raw_recorder=rxrow))
    result=dict(source=ref(__file__),config=ref(config),trial=str(trial),active_duration_s=end-start,
        independent_raw_source=raw_sources,
        supplemental_to_failed_audit=ref(failed_audit),full_capture_audit=ref(capture_path),
        global_recorder_qualified=recorder['qualified'],retained_startup_gaps=initial_gaps,
        protected_interval=dict(start=enable,end=max(parent['proof']['off']['tail_finished'],monitor['proof']['off']['tail_finished'])),
        safety_and_stop_audit_passed=not issues,issues=issues,axes=per_axis,tails=tails,targets=checks,
        native_observations=native_summary,native_at_abort=pending,native_submissions=submissions,
        normal_protocol=protocol,
        parent_failure=parent['proof']['failure'],monitor_failure=monitor['proof']['failure'],
        normal_protocol_completed=parent['completed'],release_stability_qualified=False,
        scope='Supplemental audit of the complete original enable-to-final-tail interval. Whole-recording startup gaps and unqualified flag retained; no missing data filled and no physical scoring window shortened. Performance requires separate analysis.',
        artifacts={p.name:ref(p)for p in data.iterdir()if p.is_file()},
        parent=ref(trial/'RESULT.json'),monitor=ref(trial/'monitor-result.json'))
    with Path(output).open('x')as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps({k:result[k]for k in ('active_duration_s','safety_and_stop_audit_passed','normal_protocol_completed','release_stability_qualified')}))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--trial',required=True);p.add_argument('--config',required=True);p.add_argument('--output',required=True)
    p.add_argument('--raw-observer',choices=('parent','monitor'))
    p.add_argument('--capture',required=True);p.add_argument('--failed-audit',required=True)
    a=p.parse_args();audit(a.trial,a.config,a.output,a.raw_observer,a.capture,a.failed_audit)
