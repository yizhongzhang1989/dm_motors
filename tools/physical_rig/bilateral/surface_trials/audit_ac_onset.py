"""Saved-only independent paired-onset wire, policy, physics and STOP audit."""
import collections
import hashlib
import json
from pathlib import Path
import struct
import sys
from ac_onset_contract import SOURCE, CONTRACT, LIMITS, validate_wire, validate_target, validate_run_mode
from onset_policy import Policy
from onset_native_audit import NativeAudit, receive_index, native_response
from joint_motion_review import CompactMotionReview


def read(p):
    return json.loads(Path(p).read_text())


def ref(p):
    p = Path(p)
    return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def query(row):
    d = row['data']
    return row['id']==2047 and d[0] in (1,2,3) and d[1]==0 and (
        d[2]==204 or d[2]==51 and d[3] in (7,9,10,21,22,23,32,80,81))


def driver_timing_evidence(folder):
    # This version captures `time` at control_loop entry, then consumes the
    # concurrently updated latest_target and passes that time to accept_target.
    # accepted_steady is therefore a cycle timestamp, not a receive timestamp.
    binary = Path(read(Path(folder)/'A-SPAWN.json')['command'][0])
    manifest = binary.parents[4]/'BUILD-RESULT.json'
    build = read(manifest)
    assert build['passed'] and ref(binary)==build['driver']
    for axis in ('B','C'):
        assert read(Path(folder)/(axis+'-SPAWN.json'))['command'][0]==str(binary)
    source = binary.parents[4]/'src/dm_motor_control/src/motor_node.cpp'
    evidence = ref(source)
    assert evidence['sha256']==build['sources'][str(source)]=='c07e8ed956760b27c09b9697e93f089565447ed535461ca5309bcdec72b8bf50'
    return dict(build=ref(manifest),binary=ref(binary),source=evidence,
                accepted_steady_semantics='control_loop cycle start, before atomic latest_target exchange')


def validate_command_timing(row, completion):
    cx=completion['context'];t=completion['frame']['received_steady']
    assert 0<cx['accepted_steady']<=cx['prepared_steady']
    assert row['publish_started']<=cx['prepared_steady']<=completion['selected_steady']<=completion['send_started_steady']<=t<=completion['send_completed_steady']<=cx['valid_until_steady']


def audit_target_coverage(c, source_rows, guardian_rows, fault_pause):
    published={(r['axis'],r['value']['sequence']):r for r in source_rows}
    received={(r['axis'],r['value']['sequence']):r['value'] for r in guardian_rows}
    assert len(published)==len(source_rows) and len(received)==len(guardian_rows)
    assert set(received)<=set(published)
    assert all(value==published[key]['value'] for key,value in received.items())
    missing=set(published)-set(received)
    if missing:
        # SIGSTOP also freezes the ASYNCHRONOUS publisher's DDS threads.
        # Its last sample can reach a motor reader without reaching this
        # independent reader. Only the final, immediately pre-pause pair is
        # eligible; normal operation still requires complete reader coverage.
        assert c['virtual'] and c['fault']=='moving' and fault_pause is not None
        final=max(sequence for _,sequence in published)
        assert missing<={(1,final),(3,final)}
        for key in missing:
            row=published[key]
            assert 0<=fault_pause-row['publish_completed']<2000000
    # Every missing target must also be independently reconstructed from an
    # actually transmitted command below, including policy/wire/timing checks.
    return published,received,missing


def audit_feedback_recording(c,capture,cutoff,guardian=None):
    assert capture['recording_basis']=='feedback'
    # Independent virtual devices can timestamp distinct frames in the same ns.
    # Keep frame identity; per-axis compact feedback must still be increasing.
    frames={(v['value']['can_id'],v['value']['received_steady'],tuple(v['value']['data'])):v for v in capture['received']}
    assert len(frames)==len(capture['received']) and frames
    last={};counts=collections.Counter();delivery=0
    for (_,t,_),row in frames.items():
        value=row['value'];d=value['data']
        assert value['length']==len(d)==8 and not any(value[k]for k in('extended','rtr','error','fd','brs','channel'))
        assert row['at']>=t
        if value['can_id']!=0 or d[0]not in(1,2,3,17,18,19):continue
        if d[0]in(1,2,3)and d[1]==0 and d[2]in(51,85,170):continue
        axis=str(d[0]&15);assert t>last.get(axis,0);last[axis]=t;counts[axis]+=1
        delivery=max(delivery,row['at']-t)
    assert last==capture['last_raw'] and set(last)=={'1','2','3'} and all(t>=cutoff for t in last.values())
    state_at={};state_feedback={}
    for row in capture['states']:
        v=row['value'];axis=str(row['axis']);assert v['motor_id']==row['axis'] and v['simulated']==c['virtual']
        state_at[axis]=row['at'];state_feedback[axis]=v['feedback_receive_time']*1e9
    assert state_at==capture['last_state'] and state_feedback==capture['last_state_feedback']
    assert set(state_at)=={'1','2','3'} and all(t>=cutoff for t in state_feedback.values())
    if guardian is not None:
        for row in guardian['wire']:
            if row['kind']!='RX':continue
            captured=frames[(row['id'],row['ns'],tuple(row['data']))]['value']
            assert captured['can_id']==row['id'] and captured['data']==row['data']
    return dict(passed=True,raw_feedback_counts=dict(counts),cross_frame_timestamp_collisions=len(frames)-len({key[1]for key in frames}),maximum_recorder_delivery_ms=delivery*1e-6,
                raw_and_state_coverage_after=cutoff,guardian_RX_exact_join=guardian is not None)


def audit(folder, allow_endpoint_failure=False, allow_acquisition_close_failure=False):
    P = Path(folder)
    c, parent = read(P/'config.json'), read(P/'RESULT.json')
    validate_run_mode(c)
    onset_axis=c.get('onset_witness',{}).get('axis',3)
    onset_sensor=c.get('onset_witness',{}).get('sensor','compact')
    joint_motion=onset_sensor=='output81_joint_motion'
    output_motion=onset_sensor in ('output81_motion','output81_joint_motion')
    timing_evidence = driver_timing_evidence(P)
    R = P/'runtime'
    s,g = read(R/'source-RECORDS.json'),read(R/'guardian-RECORDS.json')
    sr,gr = read(R/'source-RESULT.json'),read(R/'guardian-RESULT.json')
    endpoint_failure=not sr['passed'] and (sr['problem'] or '').startswith("AssertionError(('paired response endpoint',")
    assert not allow_endpoint_failure or endpoint_failure
    assert not endpoint_failure or allow_endpoint_failure
    acquisition_close_failure=False
    if allow_acquisition_close_failure:
        assert c.get('source_acquisition_process') and c['virtual'] and c['fault']=='none'
        ar=read(R/'acquisition-RESULT.json');failed=read(R/'ACQUISITION-FAILED.json')
        closed=read(R/'source-CONTROL-CLOSED.json');spawn=read(P/'acquisition-SPAWN.json')
        assert sr['passed'] and gr['passed'] and closed['passed'] and closed['final_off']
        assert not ar['passed'] and ar['problem']==failed['problem']=="ConnectionResetError(104, 'Connection reset by peer')"
        assert failed['pid']==spawn['pid']==ar['pid'] and failed['at']>=closed['at']
        assert closed['config_sha256']==sr['config_sha256']
        assert len([v for v in parent['children']if v['name']=='acquisition'and v['returncode']==1])==1
        acquisition_close_failure=True
    recording=None
    coordination=None
    if c.get('coordination'):
        archived=read(P/'COORDINATION-ARCHIVE.json')
        assert archived['passed'] and archived['removed_after_owned_workers_reaped'] and archived['coordination']==c['coordination']
        assert not Path(c['coordination']).exists()
        for entry in archived['archived']:
            assert Path(entry['original']).parent==Path(c['coordination']) and not Path(entry['original']).exists()
            assert Path(entry['path'])==R/Path(entry['original']).name and ref(entry['path'])=={k:entry[k]for k in('path','sha256')}
        spans=[]
        for records in(s,g,read(R/'recorder-RECORDS.json')):
            for value in records['coordination_writes']:
                times=[value[key]for key in('begun','opened','dumped','closed','linked','finished')]
                assert times==sorted(times)
                if Path(value['path']).parent==Path(c['coordination']):spans.append(times[-1]-times[0])
        assert spans
        coordination=dict(archive=ref(P/'COORDINATION-ARCHIVE.json'),marker_writes=len(spans),maximum_marker_write_ms=max(spans)*1e-6)
    if c.get('separate_recorder'):
        rr=read(R/'recorder-RESULT.json');capture=read(R/'recorder-RECORDS.json')
        ready=read(R/'RECORDER-READY.json');spawn=read(P/'recorder-SPAWN.json')
        assert rr['passed'] and rr['config_sha256']==ready['config_sha256']==ref(P/'config.json')['sha256']
        assert rr['source_sha256']==c['software']['ac_onset_recorder.py']['sha256'] and not rr['has_control_publishers']
        assert ready['pid']==spawn['pid'] and ready['start_ticks']==spawn['start_ticks']
        assert not g['completed']and not g['physical']and not s['completed']and not s['physical']
        closed=[]
        for role,result in [('source',sr),('guardian',gr)]:
            value=read(R/(role+'-CONTROL-CLOSED.json'))
            assert all(value[k]==result[k]for k in ('passed','problem','final_off','fc','fd','tail_witness','config_sha256'))
            assert value['final_off'];closed.append(value['at'])
        assert capture['cutoff']==rr['cutoff']==max(closed) and capture['last_completion']>=max(closed)
        assert rr['real_hardware']==(not c['virtual'])
        if c['virtual']:
            assert set(capture['last_physical'])=={'1','2','3'}and all(t>=max(closed)for t in capture['last_physical'].values())
        else:assert not capture['physical'] and not capture['last_physical']
        feedback_recording=None
        if c.get('recording_basis')=='feedback':feedback_recording=audit_feedback_recording(c,capture,max(closed),g)
        if 'control_replies' in capture:
            keys=lambda row:(row['axis'],row['value']['client_id'],row['value']['request_id'])
            captured={keys(row):row['value']for row in capture['control_replies']}
            assert len(captured)==len(capture['control_replies'])
            observed={keys(row):row['value']for rec in(s,g)for row in rec['replies']}
            assert observed==captured
            asked={(q['axis'],'session287-ac-onset-'+role,q['id'])for role,rec in[('source',s),('guardian',g)]for q in rec['requests']}
            assert set(captured)==asked
        g=dict(g,completed=capture['completed'],physical=capture['physical'])
        recording=dict(passed=True,result=ref(R/'recorder-RESULT.json'),records=ref(R/'recorder-RECORDS.json'),
                       readiness=ref(R/'RECORDER-READY.json'),cutoff=capture['cutoff'],feedback=feedback_recording)
    assert parent['passed']==(not endpoint_failure and not acquisition_close_failure) and c['contract']==CONTRACT and c['limits']==LIMITS
    assert c['source_publication']=='ASYNCHRONOUS'
    for r in c['software'].values():
        assert ref(r['path'])==r
    assert parent['config']==ref(P/'config.json')
    assert sr['config_sha256']==gr['config_sha256']==parent['config']['sha256']
    assert sr['source_sha256']==gr['source_sha256']==parent['runtime']['sha256']
    assert all(v['reaped'] and not Path('/proc',str(v['pid'])).exists() for v in parent['children'])
    assert sr['final_off'] and gr['final_off'] and sr['fc']==gr['fc'] and set(sr['fd'])==set(gr['fd'])=={'1','3'}
    fc={int(k):v for k,v in gr['fc'].items()};fd={int(k):v for k,v in gr['fd'].items()}
    assert set(fd)=={1,3} and fc
    for i,t in fc.items():
        assert i in (1,3) and 0<fd[i]-t<3.7e9
    fault=c['fault']!='none'
    startup=c['fault'].startswith('startup')
    fault_data=read(P/'FAULT.json') if fault else None
    fault_pause=fault_data['paused'] if fault else None
    resume_lower=None
    if fault:
        resume_lower=fault_data.get('resume_requested')
        if resume_lower is None:
            # Legacy parent records `resumed` after SIGCONT. Its RR child may
            # already have executed. Bind the exact old parent and use the
            # guaranteed 2.4 s sleep after observing the stopped child instead.
            parent_ref=parent['parent'];assert ref(parent_ref['path'])==parent_ref
            code=Path(parent_ref['path']).read_text()
            assert "time.sleep(2.4)" in code and "p.send_signal(signal.SIGCONT);fault=dict" in code
            resume_lower=fault_pause+2400000000
        assert fault_pause<resume_lower<=fault_data['resumed']
    recovery_review=None
    if c.get('bounded_stop_recovery'):
        from onset_stop_recovery_audit import review_recovery
        recovery_review={role:review_recovery(records,result,capture,role)
                         for role,records,result in [('source',s,sr),('guardian',g,gr)]}
    if c.get('private_drop_initial_stop_fd'):
        assert recovery_review['source']['retries']>=1
        first_retry=next(mark for mark in s['marks'] if mark['label']=='STOP-RETRY')
        cutoff=first_retry['requests'][0]['at']
        drops=[mark for mark in s['marks'] if mark['label']=='INJECTED-INITIAL-FD-LOSS']
        assert drops and all(v>=cutoff for v in sr['fd'].values())
        for drop in drops:
            assert drop['axis'] in (1,3) and drop['ns']<cutoff and drop['ns']<=drop['at']
            frame=[v['value']['frame'] for v in capture['completed'] if v['value']['frame']['received_steady']==drop['ns']]
            assert len(frame)==1 and frame[0]['can_id']==drop['axis'] and frame[0]['data']==[255]*7+[253]
        recovery_review['injected_initial_FD_loss']=dict(passed=True,dropped=len(drops),
                                                        received_after_retry=sr['fd'])
    if c.get('private_drop_first_observed_stop_fd'):
        drops=[v for v in s['marks']if v['label']=='INJECTED-FIRST-OBSERVED-FD-LOSS']
        releases=[v for v in s['marks']if v['label']=='FD-LOSS-RELEASE']
        assert {v['axis']for v in drops}=={1,3} and len(releases)==2 and {v['axis']for v in releases}=={1,3}
        for axis in (1,3):
            lane=[v for v in drops if v['axis']==axis];origin=lane[0]['at']
            later=[q for mark in s['marks']if mark['label']=='STOP-RETRY'for q in mark['requests']if q['axis']==axis and q['at']>origin]
            assert later;request=min(later,key=lambda q:q['at'])
            release=next(v for v in releases if v['axis']==axis)
            assert release['release_request']==request and release['first_observed_at']==origin
            assert sr['fd'][str(axis)]==release['ns']>=request['at']>origin
            for drop in lane:
                assert drop['first_observed_at']==origin and drop['ns']<=drop['at']<release['at']
                assert drop['ns']<request['at']
        for observed in drops+releases:
            frames=[v['value']['frame']for v in capture['completed']if v['value']['frame']['received_steady']==observed['ns']]
            assert len(frames)==1 and frames[0]['can_id']==observed['axis']and frames[0]['data']==[255]*7+[253]
        recovery_review['injected_first_observed_FD_loss']=dict(passed=True,dropped=len(drops),releases=releases)
    if not fault:
        assert sr['fd']==gr['fd']
    else:
        # A SIGSTOPed process may miss best-effort TX observations. The
        # independent guardian proves the original FD before resumption.
        source_stop=min(q['at'] for q in s['requests'] if q['operation']==2)
        for i in ('1','3'):
            assert sr['fd'][i]>=gr['fd'][i]
            if sr['fd'][i]!=gr['fd'][i]:
                if c.get('bounded_stop_recovery'):
                    assert recovery_review['source'] is not None
                    assert resume_lower<=source_stop<=sr['fd'][i]<s['stop_recovery']['deadline']
                    assert i in recovery_review['source']['recovery_FD']
                else:
                    assert resume_lower<=source_stop<=sr['fd'][i]<=source_stop+20000000
    if 'tail_witness' in gr:
        for result in (sr,gr):
            witness=result['tail_witness'];assert set(witness['origin'])==set(witness['last'])=={'1','2','3'}
            assert all(witness['last'][i]-witness['origin'][i]>=2100000000 for i in witness['origin'])
    if fault:
        expected='no first target startup deadline' if startup else 'source target stream expired'
        assert not gr['passed'] and expected in gr['problem'] and not sr['passed']
    else:
        assert gr['passed'] and sr['passed']==(not endpoint_failure) and sr['outcome']['reason'] in ((3,4,5,6)if output_motion else(1,2,3,4,5)if onset_axis==1 else(1,2))
    for child in parent['children']:
        assert child['returncode']==(1 if (fault and child['name'] in ('source','guardian')) or (endpoint_failure and child['name']=='source') or (acquisition_close_failure and child['name']=='acquisition') else 0)
    handshake=None
    if (R/'GUARDIAN-ARMED.json').exists():
        armed=read(R/'GUARDIAN-ARMED.json');ready=read(R/'GUARDIAN-READY.json');go_message=read(R/'GO.json')
        enables=[q for q in s['requests'] if q['operation']==1]
        assert enables and armed['pid']==ready['pid'] and armed['go_at']==go_message['at']
        assert ready['at']<=armed['go_at']<=armed['at']<=min(q['at'] for q in enables)
        assert min(q['at'] for q in enables)-armed['at']<5000000
        if fault:
            failed=read(R/'GUARDIAN-FAILED.json');assert failed['ready']and failed['armed']and failed['at']>max(fc.values())
        else:assert not(R/'GUARDIAN-FAILED.json').exists()
        handshake=dict(passed=True,go_to_armed_ms=(armed['at']-armed['go_at'])*1e-6,armed_to_enable_ms=(min(q['at'] for q in enables)-armed['at'])*1e-6)
    stop=min(v['at'] for rec in (s,g) for v in rec['marks'] if v['label']=='STOP')
    assert 0<=min(fd.values())-stop<=max(fd.values())-stop<=20000000
    tx={r['ns']:r for r in g['wire'] if r['kind']=='TX'}
    raw_rx=[r for r in g['wire'] if r['kind']=='RX']
    rxall=receive_index(raw_rx)
    assert len(tx)==sum(r['kind']=='TX' for r in g['wire'])
    rx={}
    for r in raw_rx:
        t,d=r['ns'],r['data']
        if r['id']==0 and d[0] in (1,2,3,17,18,19) and not(d[0] in (1,2,3) and d[1]==0 and d[2] in (51,85,170)):
            key=(d[0]&15,t);assert key not in rx,'Compact per-axis timestamp repeated'
            rx[key]=dict(axis=d[0]&15,status=d[0]>>4,p=(d[1]*256+d[2])*25/65535-12.5,
                       v=(d[3]*16+d[4]//16)*100/4095-50,at=r['at'])
    if 'tail_witness' in gr:
        for i in ('1','2','3'):
            for field in ('origin','last'):
                sample=rx[int(i),gr['tail_witness'][field][i]];assert sample['axis']==int(i) and sample['status']==0
    for t,r in tx.items():
        i,d=r['id'],r['data']
        if d==[255]*7+[252]:
            assert i in fc and t==fc[i]
        elif d==[255]*7+[253]:
            assert i in (1,2,3,257,513,769,258,514,770,259,515,771)
        elif i in (1,2,3):
            assert i in (1,3) and t<fd[i]
            validate_wire(i,d)
        else:
            assert query(r)
    completions={r['value']['frame']['received_steady']:r['value'] for r in g['completed']}
    assert len(completions)==len(g['completed'])
    ids=[v['dispatch_id'] for v in completions.values()]
    assert len(set(ids))==len(ids) and all(b>a for a,b in zip(ids,ids[1:]))
    lo,hi=min(fc.values())-5000000,max(fd.values())+2100000000
    assert {t for t in tx if lo<=t<=hi}=={t for t in completions if lo<=t<=hi}
    active=[v['dispatch_id'] for t,v in completions.items() if lo<=t<=hi]
    assert all(b==a+1 for a,b in zip(active,active[1:]))
    # Discovery/tail edges may miss read-only observations, never a motor command.
    for t in set(tx)-set(completions):
        assert query(tx[t]) and (t<min(fc.values())-5.1e9 or t>hi)
    for t in set(completions)-set(tx):
        v=completions[t];f=v['frame']
        assert not v['context']['present']
        if query(dict(id=f['can_id'],data=f['data'])):
            assert t<min(fc.values())-5.1e9 or t>hi
        else:
            # Split recorder outlives the paused source and captures redundant
            # post-resume DISABLEs after the guardian's complete raw tail.
            assert recording is not None and fault and t>max(tx) and t>hi
            assert f['data']==[255]*7+[253]and f['can_id']in(1,2,3,257,513,769,258,514,770,259,515,771)
            axis=f['can_id']&255
            requests=[q for q in s['requests']if q['axis']==axis and q['operation']==2]
            if c.get('bounded_stop_recovery'):
                assert 1<=len(requests)<=20 and any(0<=t-q['at']<=20000000 for q in requests)
            else:assert len(requests)==1 and 0<=t-requests[0]['at']<=20000000
    published,inputs,boundary_missing=audit_target_coverage(c,s['published'],g['inputs'],fault_pause)
    n=len(published)//2
    assert set(published)=={(i,k) for k in range(1,n+1) for i in (1,3)}
    assert (n==0)==startup
    max_late=max_gap=0
    expected_codes={}
    native_witness=None
    compact_witness=CompactMotionReview(sr['source_start']*1e-9,-c['direction']) if joint_motion and n else None
    if n:
        assert s['baseline']==g['baseline']
        if output_motion:
            live_epoch=read(R/'RECORDER-READY.json')['epoch']
            assert live_epoch>0 and all(row['value']['epoch']==live_epoch for rec in(s,g)for row in rec['statuses'])
            assert c['virtual']or live_epoch==c['epoch']
            native_witness=NativeAudit(s,sr['source_start'],live_epoch,SOURCE,c['direction'],tx,rxall)
        with Policy(c['policy']['path'],c['policy']['sha256'],sr['source_start']*1e-9,None if output_motion else s['baseline'][str(onset_axis)],c['direction'],axis=onset_axis,sensor=onset_sensor) as policy:
            previous=None
            for k in range(1,n+1):
                a,p=published[(1,k)],published[(3,k)]
                assert a['feedback_ns']==p['feedback_ns'] and a['at']==p['at']
                sample=rx[3,p['feedback_ns']]
                assert sample['axis']==3 and sample['status']==1
                assert abs(sample['p']-p['feedback_position'])<1e-12 and abs(sample['v']-p['feedback_velocity'])<1e-12
                assert 0<=p['at']-p['feedback_ns']<20000000
                witness_ns=p['feedback_ns'];witness=sample
                if onset_axis==1:
                    af=p['A_feedback'];assert af==a['A_feedback']
                    witness_ns=af['ns'];witness=rx[1,witness_ns]
                    assert witness['axis']==1 and witness['status']==1
                    assert abs(witness['p']-af['position'])<1e-12 and abs(witness['v']-af['velocity'])<1e-12
                    assert witness_ns<=af['received_at']<=p['at'] and af['received_at']-witness_ns<8000000 and p['at']-witness_ns<20000000
                if output_motion:
                    assert a['native_indices']==p['native_indices']
                    native_witness.consume(p['at'],p['native_indices'],policy)
                else:policy.observe(witness_ns*1e-9,witness_ns,witness['p'],witness['v'])
                if joint_motion:
                    policy.observe(witness_ns*1e-9,witness_ns,witness['p'],witness['v'])
                    compact_witness.observe(witness_ns*1e-9,witness_ns,witness['p'],witness['v'])
                if onset_axis==1 and abs(sample['p']-s['baseline']['3'])>=c['onset_witness']['c_travel_reserve']:policy.brake_for_travel_reserve()
                target=policy.at(k-1,p['at']*1e-9) if joint_motion else policy.at(k-1)
                assert target.phase!=3 and p['phase']==('settle','ramp','brake')[target.phase] and p['reason']==target.reason
                if output_motion and target.reason==6 and (k==1 or published[(3,k-1)]['phase']!='brake'):
                    assert native_witness.reference.evidence['sustained']
                    if joint_motion:assert compact_witness.evidence(p['at']*1e-9)['supported']
                expected_codes[(1,k)]=(32767,target.a_velocity_code,0,target.a_damping_code,target.a_torque_code)
                expected_codes[(3,k)]=(32767,target.velocity_code,0,target.damping_code,target.torque_code)
                for i,row in ((1,a),(3,p)):
                    q=row['value'];validate_target(i,k,q['target'],c['direction'])
                    assert q['target']==target.parameters(i) and q['request_id']==q['sequence']==k and q['client_id']==SOURCE and q['valid_for']==.03 and not q['token'] and not q['hold_until_lease_expiry']
                    assert row['due']==sr['source_start']+(k-1)*2000000
                    assert row['due']<=row['at']<=row['publish_started']<=row['publish_completed']<=row['due']+1000000
                    max_late=max(max_late,row['publish_completed']-row['due'])
                if previous is not None:
                    gap=a['publish_started']-previous
                    assert 0<gap<=4000000;max_gap=max(max_gap,gap)
                previous=a['publish_started']
            if not fault:
                if output_motion:
                    done=next(v for v in s['marks']if v['label']=='done')
                    native_witness.consume(done['at'],done['native_indices'],policy)
                if joint_motion:
                    af=done['A_feedback'];sample=rx[1,af['ns']]
                    assert sample['axis']==1 and sample['status']==1
                    assert abs(sample['p']-af['position'])<1e-12 and abs(sample['v']-af['velocity'])<1e-12
                    assert af['ns']<=af['received_at']<=done['at'] and af['received_at']-af['ns']<8000000 and done['at']-af['ns']<20000000
                    policy.observe(af['ns']*1e-9,af['ns'],af['position'],af['velocity'])
                end=policy.at(n,done['at']*1e-9) if joint_motion else policy.at(n)
                assert end.phase==3 and end.reason==sr['outcome']['reason']
    first_typed={i:min([t for t,v in completions.items() if v['context']['present'] and v['frame']['can_id']==i]+[stop]) for i in (1,3)}
    go=read(R/'GO.json')['at']
    selected=collections.Counter();previous={1:0,3:0};max_full=max_age=max_transit=0.
    cycle_before_publication={}
    for t,v in completions.items():
        f,cx,res=v['frame'],v['context'],v['residual'];i=f['can_id'];d=f['data']
        if t in tx:
            assert tx[t]['id']==i and tx[t]['data']==d
        if not cx['present']:
            if i in (1,3) and d not in ([255]*7+[252],[255]*7+[253]):
                assert d==[127,255,127,240,0,0,7,255]
                assert (i in fc and fc[i]-5000000<t<first_typed[i] and t<(stop if startup else go+50000000)) or stop<=t<=fd[i]
            continue
        assert i in fc and fc[i]<t<fd[i] and t in tx
        assert cx['motor_id']==i and cx['source_id']==SOURCE and not cx['held'] and cx['absolute_position_valid'] and cx['publisher_id']
        key=(i,cx['source_sequence']);row=published[key];q=row['value']
        assert cx['source_sequence']>=previous[i];previous[i]=cx['source_sequence'];selected[key]+=1
        assert cx['source_stamp_ns']==q['header']['stamp']['sec']*10**9+q['header']['stamp']['nanosec']
        assert all(cx[k]==q['target'][k] for k in ('position','velocity','kp','kd')) and cx['feedforward']==q['target']['torque']
        assert (cx['mapping_p'],cx['mapping_v'],cx['mapping_t'])==(12.5,50.,10.) and res['fault']==0
        sample=rx[i,cx['feedback_received_steady']]
        assert sample['axis']==i and sample['status']==1
        assert abs(sample['p']-cx['feedback_position'])<1e-12 and abs(sample['v']-cx['feedback_velocity'])<1e-12
        validate_command_timing(row,v)
        if cx['accepted_steady']<row['publish_started']:
            cycle_before_publication[key]=row['publish_started']-cx['accepted_steady']
        assert cx['feedback_received_steady']<=cx['prepared_steady']
        age=v['send_completed_steady']-cx['feedback_received_steady'];assert age<=20000000;max_age=max(max_age,age)
        transit=v['send_completed_steady']-row['publish_started']
        # Repeated identical commands while the source is deliberately paused
        # are the held-input fault being tested, not a new DDS transfer.
        if fault_pause is None or t<=fault_pause or selected[key]==1:
            max_transit=max(max_transit,transit)
        bits=validate_wire(i,d);assert bits==expected_codes[key]
        full=(bits[1]*100/4095-50-sample['v'])*bits[3]*5/4095+bits[4]*20/4095-10
        assert abs(full)<=.8;max_full=max(max_full,abs(full))
        if i==1:
            assert res['mode']==1 and res['selected_code']==bits[4] and res['requested']==q['target']['torque']
            assert abs(res['full_native']-full)<2e-12 and abs(res['decoded']-(bits[4]*20/4095-10))<1e-12
            assert abs(res['residual'])<1e-12
        else:
            assert res['mode']==0
    assert boundary_missing<=set(selected), 'missing guardian target has no independent wire reconstruction'
    compact={};physics={};tail={}
    for i in (1,2,3):
        lane=sorted((t,v) for (axis,t),v in rx.items() if axis==i);assert len(lane)>100
        cut=fd.get(i,max(fd.values()))
        active_travel=max(abs(v['p']-g['baseline'][str(i)]) for t,v in lane if t<cut)
        travel=max(abs(v['p']-g['baseline'][str(i)]) for t,v in lane)
        speed=max(abs(v['v']) for t,v in lane)
        whole_delivery=max(v['at']-t for t,v in lane)
        armed_lane=[(t,v) for t,v in lane if t>=go]
        delivery=max(v['at']-t for t,v in armed_lane)
        assert max(b[0]-a[0] for a,b in zip(armed_lane,armed_lane[1:]))<20000000
        assert active_travel<(.005 if i==2 else .020) and travel<(.005 if i==2 else .20) and speed<.5 and delivery<8000000
        if i not in fc:assert all(v['status']==0 for t,v in lane)
        if i==2:
            assert all(v['status']==0 and c['lower']+.15<c['origins']['2']+v['p']-g['baseline']['2']<c['upper']-.15 for t,v in lane)
        off=next(t for t,v in lane if t>=max(fd.values()) and v['status']==0)
        after=[(t,v) for t,v in lane if t>=off]
        assert off-max(fd.values())<50000000 and all(v['status']==0 for t,v in after)
        assert after[-1][0]-off>=2100000000 and max(b[0]-a[0] for a,b in zip(after,after[1:]))<20000000
        compact[i]=dict(active_travel=active_travel,whole_travel=travel,speed=speed,max_delivery_ms=delivery*1e-6,whole_capture_max_delivery_ms=whole_delivery*1e-6)
        tail[i]=(after[-1][0]-off)*1e-9
        if c['virtual']:
            truth=[v['value'] for v in g['physical'] if v['value']['motor_id']==i];assert len(truth)>100
            assert all(not v['error'] and v['virtual_bus_confirmed'] and not v['feedback_paused'] and v['rejected_commands']==0 and v['contact_torque']==0 for v in truth)
            speed=max(abs(v['velocity']) for v in truth);travel=max(abs(v['position']-truth[0]['position']) for v in truth)
            active=max([abs(v['position']-truth[0]['position']) for v in truth if v['enabled']]+[0.])
            torque=max(abs(v['motor_torque']) for v in truth)
            assert speed<.5 and active<.020 and travel<(.005 if i==2 else .20) and torque<.8
            if i==2:assert not any(v['enabled'] for v in truth)
            physics[i]=dict(speed=speed,active_travel=active,whole_travel=travel,torque=torque)
    recovery_reply_ms=0.
    for role,rec in [('guardian',g),('source',s)]:
        requests=[v for v in rec['requests'] if v['operation']==2];assert {v['axis'] for v in requests}=={1,2,3}
        for q in requests:
            replies=[v for v in rec['replies'] if v['axis']==q['axis'] and v['value']['client_id']=='session287-ac-onset-'+role and v['value']['request_id']==q['id']]
            assert len(replies)==1 and replies[0]['value']['success']
            elapsed=replies[0]['at']-q['at']
            if fault and role=='source':
                assert q['at']>=resume_lower and max(fd.values())<resume_lower
                assert 0<=elapsed<=1000000000  # existing failed-source cleanup bound
                recovery_reply_ms=max(recovery_reply_ms,elapsed*1e-6)
            else:assert 0<=elapsed<=50000000
    native={1:[],3:[]}
    for row in g['observations']:
        v=row['value']
        if not v['valid']:continue
        i=v['motor_id'];assert i in (1,3) and v['register_address']==81 and v['sensor']=='output_encoder' and v['source_id']==SOURCE
        assert v['requested_steady']<=v['tx_steady']<=v['rx_steady']<=v['completed_steady'] and v['completed_steady']-v['requested_steady']<20000000
        assert tx[v['tx_steady']]['data']==[i,0,51,81,0,0,0,0] and tx[v['tx_steady']]['id']==2047
        response=native_response(rxall,v['rx_steady'],i,v['raw_value']);assert response['id']==0 and response['data'][:4]==[i,0,51,81]
        raw=int.from_bytes(bytes(response['data'][4:]),'little');assert raw==v['raw_value'] and struct.unpack('<f',struct.pack('<I',raw))[0]==v['output_position']
        native[i].append(v['rx_steady'])
    if not startup:
        for i in (1,3):
            lane=sorted(t for t in native[i] if fc[i]<=t<fd[i]);assert lane and lane[0]-fc[i]<50000000
            assert max(b-a for a,b in zip(lane,lane[1:]))<20000000 and fd[i]-lane[-1]<20000000
    endpoint=None;motion_qualified=None
    if not fault:
        marks={v['label']:v for v in s['marks']};end=marks['done']['at']
        assert .500<=(end-marks['brake']['at'])*1e-9<=.506
        endpoint={}
        for i in (1,3):
            lane=[v for (axis,t),v in rx.items() if axis==i and end-100000000<=t<=end];assert len(lane)>=30
            endpoint[i]=dict(centered_speed=max(abs(v['v']+50/4095) for v in lane),position_span=max(v['p'] for v in lane)-min(v['p'] for v in lane))
        endpoint_ok=all(v['centered_speed']<=100/4095+1e-12 for v in endpoint.values()) and endpoint[3]['position_span']<=2*25/65535
        source_ok=sr['outcome']['tail_position_span']<=2*25/65535 and max(sr['outcome']['tail_centered_speed'],sr['outcome']['tail_A_centered_speed'])<=100/4095+1e-12
        assert source_ok==(not endpoint_failure)
        if not endpoint_failure:assert endpoint_ok
        endpoint=dict(raw=endpoint,raw_passed=endpoint_ok,source=sr['outcome'],source_passed=source_ok)
        if onset_axis==1:
            done=marks['done'];last_a=rx[1,done['a_feedback_ns']]
            assert last_a['axis']==1 and abs(last_a['p']-done['a_position'])<1e-12 and 0<=end-done['a_feedback_ns']<20000000
            progress=max(-c['direction']*(p-s['baseline']['1'])for p in[done['a_position']]+[published[(1,k)]['A_feedback']['position']for k in range(1,n+1)])
            motion_qualified=sr['outcome']['reason']in(1,2)and progress>=4*25/65535-1e-12
            if output_motion:
                motion_qualified=sr['outcome']['reason']==6
                assert sr['outcome']['onset_sensor']==onset_sensor
            assert sr['outcome']['onset_axis']==1 and abs(sr['outcome']['A_max_directed_progress']-progress)<1e-12
            assert sr['outcome']['A_motion_qualified']==motion_qualified and sr['outcome']['travel_reserve_stop']==(sr['outcome']['reason']==5)
    fault_result=None
    if fault:
        f=read(P/'FAULT.json');assert f['paused']<min(fd.values())<=max(fd.values())<f['resumed']
        go=read(R/'GO.json')['at']
        if startup:
            assert 50000000<=stop-go<52000000 and max(fd.values())-go<70000000
            expected={1} if c['fault']=='startup_A' else {3} if c['fault']=='startup_C' else {1,3}
            assert set(fc)==expected
        else:
            assert max(fd.values())-f['paused']<30000000
            near=[v['value'] for v in g['physical'] if v['value']['motor_id']==onset_axis and abs(v['value']['simulation_time']*1e9-f['paused'])<5000000]
            assert near and any(v['enabled'] and abs(v['velocity'])>=.025 for v in near)
            for i in (1,3):
                last=published[(i,n)]['publish_started'];assert fd[i]-last<30000000
        fault_result=dict(source_paused_through_both_FD=True,resume_interval=[resume_lower,f['resumed']],pause_to_both_FD_ms=(max(fd.values())-f['paused'])*1e-6,source_recovery_reply_ms=recovery_reply_ms,source_observed_first_FD=sr['fd']==gr['fd'],bounded_stop_recovery=recovery_review)
    timing_evidence.update(cycle_before_publication_targets=len(cycle_before_publication),maximum_cycle_lead_us=max(cycle_before_publication.values(),default=0)*1e-3)
    legacy_check=None
    if not c['virtual']:
        for records in(s,g):
            lane=records['legacy'];assert len(lane)>10
            assert max(b['at']-a['at']for a,b in zip(lane,lane[1:]))<100000000
            for row in lane:
                v=row['value'];assert v['phase']==0 and v['controller_source']=='bilateral_b38c17e24969a0fc' and v['command_count']==10637 and v['disturbance_id']==6 and v['angle_offset_id']==0 and not v['disturbance_active']and not v['angle_offset_active']and v['angle_offset_target']==0.
        legacy_check=dict(passed=True,source_messages=len(s['legacy']),guardian_messages=len(g['legacy']))
    execution_passed=max_transit<6000000 and not endpoint_failure and not acquisition_close_failure
    response_passed=None if fault else not endpoint_failure and (onset_axis==3 or motion_qualified)
    return dict(passed=execution_passed and (fault or response_passed),execution_passed=execution_passed,integrity_passed=True,response_passed=response_passed,motion_qualified=motion_qualified,full_moving_release_qualified=False,endpoint_failure_captured=endpoint_failure,acquisition_close_failure_captured=acquisition_close_failure,endpoint=endpoint,legacy=legacy_check,timing_model_qualified=max_transit<6000000,timing_model_limit_ms=6.,driver_timing=timing_evidence,coordination=coordination,independent_recording=recording,guardian_handshake=handshake,parent=ref(P/'RESULT.json'),configuration=ref(P/'config.json'),source_records=ref(R/'source-RECORDS.json'),guardian_records=ref(R/'guardian-RECORDS.json'),published_pairs=n,
                output_motion_witness=None if native_witness is None else dict(consumed_observations=native_witness.cursor,maximum_age_ms=native_witness.maximum_age_ns*1e-6,raw_TX_RX_joined=True,independent_window_check=True),
                guardian_target_coverage=dict(published=len(published),received=len(inputs),complete=not boundary_missing,
                    interrupted_final_targets=[dict(axis=i,sequence=k,wire_commands=selected[(i,k)],publication_to_pause_us=(fault_pause-published[(i,k)]['publish_completed'])*1e-3)for i,k in sorted(boundary_missing)]),
                selected_commands=sum(selected.values()),unselected_targets=len(set(published)-set(selected)),repeated_targets=sum(v-1 for v in selected.values()),
                max_source_gap_ms=max_gap*1e-6,max_publish_lateness_ms=max_late*1e-6,max_send_age_ms=max_age*1e-6,max_publish_to_send_ms=max_transit*1e-6,
                maximum_full_native=max_full,compact=compact,physics=physics,disabled_tail_s=tail,native81_counts={k:len(v) for k,v in native.items()},
                stop_to_both_FD_ms=(max(fd.values())-stop)*1e-6,fault=fault_result,real_hardware=not c['virtual'],hardware_admission=False)


if __name__=='__main__':
    args=sys.argv[1:];allow_failure=args[-1]=='--allow-endpoint-failure'
    if allow_failure:args=args[:-1]
    folder,output=args
    result=audit(folder,allow_failure);result['auditor']=ref(__file__)
    with Path(output).open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps({k:result[k] for k in ('passed','published_pairs','max_publish_lateness_ms','max_publish_to_send_ms','stop_to_both_FD_ms','fault')}))
    if not result['passed']:raise SystemExit(2)
