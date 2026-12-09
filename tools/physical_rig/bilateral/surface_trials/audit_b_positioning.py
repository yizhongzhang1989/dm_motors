"""Read-only B retreat audit; auxiliary positioning earns no bilateral credit."""
import bisect
import json
import math
from pathlib import Path
import struct
import subprocess
import time
from build_unloaded_runtime import reference as ref
from prepare_unloaded_profile import put
from unloaded_runtime_context import read, checked
from b_positioning_profile import validate, static_pose, BIN

UPPER=-328.99126610741183
LOWER=-334.6834718193886


def require(value, message):
    if not value:
        raise ValueError(message)


def wire_review(wire, commands, config, replay, output):
    """Independent decoder plus the exact compiled source governor replay."""
    checked(replay);raw={};targets=[];allcommands=list(commands)
    for row in wire:
        data=bytes.fromhex(row['data'])
        require(row['kind'] in ('TX','RX') and len(data)==row['length']==8 and row['channel']==0
            and not any(row[k] for k in ('fd','brs','extended','rtr','error')), 'Raw frame envelope differs')
        if row['kind']=='TX' and row['id']!=2:
            if row['id'] in {i+256*j for i in (1,2,3)for j in range(4)}:
                require(data==bytes([255]*7+[253]),'Unexpected A/C or alternate-mode activity')
            else:
                require(row['id']==2047 and data[0]in(1,2,3) and data[1]==0 and
                    ((data[2]==204 and data[3:]==bytes(5)) or (data[2]==51 and data[4:]==bytes(4)) or
                     (data[2:4]==bytes([85,9]) and data[4:]==struct.pack('<I',{1:4000,2:1000,3:2000}[data[0]]))), 'Unexpected maintenance write')
        if row['kind']=='TX' and row['id']==2:
            if data in (bytes([255]*7+[252]),bytes([255]*7+[253])):continue
            require(len(data)==8,'Invalid B target length')
            p=(data[0]<<8)|data[1];v=(data[2]<<4)|(data[3]>>4)
            kp=((data[3]&15)<<8)|data[4];kd=(data[5]<<4)|(data[6]>>4);ff=((data[6]&15)<<8)|data[7]
            require(p==32767 and v==2047 and kp==0 and ((kd==1638 and 1990<=ff<=2106) or (kd==0 and ff==2047)), 'B raw target outside selected scope')
            bound=abs(kd*5/4095*(v*100/4095-50)+ff*20/4095-10)+kd*5/4095*.2
            require(bound<=.8,'B raw target effort bound')
            targets.append(dict(at=row['ns']*1e-9,kd=kd,ff=ff,bound=bound))
        if row['kind']!='RX' or row['id']!=0:continue
        if data[0]in(1,2,3) and data[1]==0 and data[2]in(51,85,170):continue
        axis=data[0]&15
        require(axis in (1,2,3),'Unexpected raw feedback axis')
        x=dict(p=((data[1]<<8)|data[2])*25/65535-12.5,v=((data[3]<<4)|(data[4]>>4))*100/4095-50,
            torque=(((data[4]&15)<<8)|data[5])*20/4095-10,status=data[0]>>4,temperatures=list(data[6:]))
        require((axis,row['ns']) not in raw,'Duplicate raw feedback identity')
        raw[axis,row['ns']]=x
        delta=x['p']-config['native'][str(axis)];absolute=config['absolute'][str(axis)]+delta
        require(abs(x['v'])<=(.2 if axis==2 else .5) and abs(x['torque'])<=.8 and max(x['temperatures'])<(48 if axis==3 else 50),'Raw speed/effort/temperature guard')
        if axis==2:
            require(x['status'] in (0,1) and -.04<=delta<=2*BIN and absolute-BIN>=LOWER+.15 and absolute+BIN<=UPPER+.003,'B raw direction/travel/corridor guard')
        else:require(x['status']==0 and abs(delta)<=.02,'A/C moved or enabled during B-only task')
    require(all(any(a==axis for a,ns in raw) for axis in (1,2,3)) and targets,'All raw axes and actual B targets required')
    selected=[r for r in allcommands if r['phase']=='plan'];require(bool(selected),'No source governor decisions')
    replay_rows=[];acc=(2042.5)*20/4095-10;max_error=0.;last_ns=-1;last_elapsed=-1.;byff={}
    for index,row in enumerate(selected,1):
        ns=row['decision_feedback_ns'];x=raw[2,ns];elapsed=row['sample_elapsed']
        age=row['monotonic_before']-ns*1e-9
        require(all(math.isfinite(row[k])for k in ('sample_elapsed','monotonic_before','decision_feedback_age','governor_accumulator')) and
            0<=age<.020 and abs(age-row['decision_feedback_age'])<1e-9,'Source used stale or mismatched feedback age')
        require(ns>=last_ns and elapsed>=last_elapsed and x['status']==1 and x['p']==row['decision_native_position'] and x['v']==row['decision_velocity'],'Source decision/raw feedback mismatch')
        require(row['governor_ticks']==index and row['position']==row['velocity']==row['kp']==0 and row['kd']==1638.5*5/4095,'Source target/tick mismatch')
        q=config['absolute']['2']+(x['p']-config['native']['2'])
        if row['surface_phase']==5:
            acc=min(2106.5*20/4095-10,max(1990.5*20/4095-10,acc+min(.1,max(-.1,4*(-.02-(x['v']+50/4095))))*.002))
            code=max(1990,min(2106,int((acc+10)*4095/20)))
        else:
            require(row['surface_phase']==6 and q<=UPPER-.024,'Source completed before target clearance');code=2052
        require(row['governor_force_code']==code and row['torque']==(code+.5)*20/4095-10,'Source torque/phase mismatch')
        error=abs(acc-row['governor_accumulator']);require(error<1e-12,'Accumulator replay mismatch');max_error=max(max_error,error)
        replay_rows.append((elapsed,q,x['v'],code,row['surface_phase'],index));last_ns=ns;last_elapsed=elapsed
    require(selected[-1]['surface_phase']==6,'Normal source completion required')
    for row in allcommands:
        if row['phase'] not in ('arming','plan'):continue
        ff=int((row['torque']+10)*4095/20)
        require(row['position']==row['velocity']==row['kp']==0 and row['kd']==1638.5*5/4095 and
            ((row['phase']=='arming' and ff==2047) or (row['phase']=='plan' and 1990<=ff<=2106)),'Emitted B source tuple differs')
        byff.setdefault(ff,[]).append(row['monotonic_before'])
    for stamps in byff.values():stamps.sort()
    joined=0;worst=0.
    for target in targets:
        if target['kd']==0:continue
        stamps=byff.get(target['ff'],[]);i=bisect.bisect_right(stamps,target['at'])-1
        require(i>=0 and target['at']-stamps[i]<=.05,'Actual B TX has no matching published tuple within lease')
        joined+=1;worst=max(worst,target['at']-stamps[i])
    require(joined>0,'No full-D B targets')
    output=Path(output);inputs=output/'actual-inputs.txt'
    with inputs.open('x')as stream:
        for row in replay_rows:stream.write(' '.join(map(repr,row))+'\n')
    result=subprocess.run([replay['path'],str(inputs)],capture_output=True,text=True,timeout=10)
    receipt=put(output/'COMPILED-REPLAY.json',dict(binary=replay,inputs=ref(inputs),returncode=result.returncode,stdout=result.stdout,stderr=result.stderr))
    require(result.returncode==0 and result.stdout.strip()==f'{len(replay_rows)} exact actual phase/force/tick decisions','Complete compiled replay failed')
    return dict(passed=True,raw_counts={str(a):sum(k[0]==a for k in raw) for a in (1,2,3)},source_decisions=len(selected),
        compiled_replay=receipt,maximum_accumulator_error=max_error,full_D_TX_joined=joined,maximum_TX_age=worst,
        maximum_transmitted_effort_bound=max(x['bound'] for x in targets),
        TX_scope='Matching prior host publication within lease; not device acknowledgment or one-to-one causality')


def audit(*, task_reference, terminal_reference, restoration_preparation, completed_reference, fresh_reference, output):
    """Run only after stopped owner, ordinary restoration and final fresh read."""
    from run_unloaded_lifecycle import terminal_proof
    c=read(task_reference);profile=validate(read(c['runtime_profile']),c['current_binding']);task=Path(c['task_directory'])
    require(c['hardware_admission'] is True and not profile['provenance']['software_fixture'],'Actual task evidence required')
    recovery=read(restoration_preparation);rc=read(recovery['configuration']);proof=terminal_proof(terminal_reference,rc)
    execution=read(ref(task/'EXECUTION.json'))
    require(execution['task_configuration']==task_reference and execution['recovery_preparation']==restoration_preparation,'Execution/recovery mismatch')
    checks=read(execution['recovery_checks'])
    require(rc['hardware_admission'] is True and checks['passed'] is True and checks['hardware_admission'] is True
        and checks['plan']==recovery['plan'] and checks['bindings']==recovery['bindings'],'Actual prepared recovery checks required')
    require(proof['task_configuration']==task_reference and rc['task_plan']==ref(task/'PARENT-CONFIG.json') and rc['purpose']=='restoration','Restoration/task mismatch')
    completed=read(completed_reference)
    require(completed_reference==ref(Path(rc['paths']['binding'])/'COMPLETED.json') and completed['completed'] and completed['B_reference_preserved']
        and completed['C_plan']==profile['retained_C_plan'] and completed['recovery_binding']==c['current_binding']
        and completed['receipt']==ref(rc['paths']['receipt']),'Ordinary restoration did not preserve B/C binding')
    transition=read(ref(rc['paths']['receipt']));finalizer=read(ref(Path(recovery['output'])/'FINALIZER-RUN.json'))
    require(transition['returncode']==finalizer['returncode']==0 and transition['child_exit_confirmed'] and finalizer['child_exit_confirmed'],'Normal restoration/finalizer did not exit successfully')
    fresh=read(fresh_reference);require(fresh['checked_at']>=finalizer['finished'],'Fresh read precedes restoration');static_pose(fresh,profile)
    for port in ('8081','8082','8088'):
        item=fresh['snapshot'][port];state=item['state']
        require(item['connected'] and state['ready'] and state['feedback_fresh'] and state['absolute_position_valid'] and
            state['phase']==state['status']==0 and not state['active_source'] and not state['target_active'],'Final axis is not fresh and disabled')
    gap=UPPER-fresh['snapshot']['8082']['state']['position'];require(.022<=gap<=.026,'Final B clearance outside original main-entry interval')
    root=read(proof['result']);require(root['full_protocol_complete'] and root['parent_returncode']==0 and not root['wire_issues'],'B root protocol incomplete')
    require(all(x['returncode']==0 and not x['forced'] for x in root['owned_children']),'B child failed or was forced')
    for role in ('owner','monitor'):
        result=read(ref(task/'workflow'/role/'RESULT.json'));stop=result['stop']
        require(stop['passed'] and stop['observed_settled'] and result['raw_violation'] is None and stop['recorded_violation'] is None,'B source/monitor STOP failed')
        if role=='owner':require(result['pre_enable_datagram'] and result['normal_terminal']['accepted'],'B source normal terminal not accepted')
    output=Path(output);output.mkdir()
    paths=[task/'wire.jsonl',task/'workflow/owner/source-commands.jsonl'];streams=[]
    for path in paths:
        with path.open()as stream:streams.append([json.loads(line)for line in stream])
    wire=wire_review(*streams,read(ref(task/'CONFIG.json')),profile['compiled_replay'],output)
    return put(output/'REVIEW.json',dict(passed=True,normal_positioning_completed=True,task=task_reference,terminal=terminal_reference,
        restoration=restoration_preparation,current_binding=completed_reference,current_wrapper=ref(rc['paths']['wrapper']),
        current_fresh=fresh_reference,static_entry=profile['provenance']['static_entry'],upper_clearance=gap,wire=wire,
        evidence=[ref(p)for p in paths],auditor=ref(__file__),hardware_admission=False,full_usability_qualified=False,complete_cycles_added=0))


def bind_main_entry(*, review_reference, execution_contract, output):
    """Publish the existing main-stage input only from this phase's B audit."""
    review=read(review_reference);c=read(review['task']);profile=validate(read(c['runtime_profile']),c['current_binding'])
    phase=read(execution_contract);execution=read(ref(Path(c['task_directory'])/'EXECUTION.json'))
    require(review.get('passed') is True and review.get('normal_positioning_completed') is True and review['auditor']==ref(__file__)
        and c['hardware_admission'] is True and profile['provenance']['software_fixture'] is False,'Actual selected B positioning audit required')
    require(c['execution_contract']==execution_contract and profile['provenance']['execution_contract']==execution_contract
        and review['static_entry']==profile['provenance']['static_entry'] and phase['B_trial']==c['trial_id']
        and phase['B_physical_invocation']==execution['physical_invocation'] and phase['active_physical_invocation']==execution['physical_invocation']+1
        and phase['maximum_B_calls']==phase['maximum_AB_calls']==1 and phase['maximum_AC_calls']==0,'Main entry belongs to another prospective phase')
    require(phase['hardware_admission'] is True and time.monotonic()<phase['preparation_deadline']
        and time.monotonic()+210<phase['phase_deadline'] and not Path(phase['closed_marker']).exists(),'Main entry preparation is closed or expired')
    for key in ('current_binding','current_wrapper','current_fresh','static_entry'):checked(review[key])
    static_pose(read(review['current_fresh']),profile)
    require(.022<=review['upper_clearance']<=.026,'Main entry clearance differs')
    return put(output,dict(passed=True,normal_restoration_complete=True,current_wrapper=review['current_wrapper'],
        current_binding=review['current_binding'],static_entry=review['static_entry'],positioning_review=review_reference,
        execution_contract=execution_contract,hardware_admission=False))
