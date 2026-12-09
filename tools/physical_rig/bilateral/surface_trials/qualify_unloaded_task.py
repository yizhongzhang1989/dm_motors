"""Offline task-owner integration; synthetic entry and impossible process IDs.

Generated IDLE/trial/entry programs must reject software scope before ROS I/O.
Only harmless Python validation processes are spawned. Hardware admission stays
false; saved hardware captures provide schemas, never new measurements.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import subprocess
import struct
import sys
from unittest.mock import patch
from types import SimpleNamespace

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from prepare_unloaded_task import prepare_base,prepare_entry,bind_timing
from unloaded_runtime_context import read, HELD_PROFILE_ID


def fixture(root,qualification_root,role,bundle_ref):
    q=Path(qualification_root);w=q.parent;root=Path(root);root.mkdir()
    selected=q/('software-fixture-baseline003'if role=='active'else'software-fixture-passive005')
    profile=reference(selected/'profile/PROFILE.json');p=read(profile)
    previous=read(reference(q/('lifecycle-'+role+'-restoration-fixture003/PREPARATION.json')))
    lifecycle=read(previous['configuration'])
    core=lifecycle['current_binding'];wrapper=lifecycle['current_wrapper']
    base_env=reference(selected/'ENVIRONMENT.json')
    phase=reference(q/'INITIAL.json');runtime=reference(q/'runtime/BUILD.json')
    fresh=read(reference(q/'FRESH002.json'))
    fresh['snapshot']['8082']['state']['position']=-328.99126610741183-.2
    for port in('8081','8082','8088'):
        fresh['snapshot'][port]['state']['absolute_position']=fresh['snapshot'][port]['state']['position']
    native=p['anchor']*25/65535-12.5
    fresh['snapshot']['8088']['state'].update(position=native,native_position=native,absolute_position=native)
    fresh['software_fixture']=True
    after=put(root/'SYNTHETIC-AFTER.json',fresh)
    result=put(root/'SYNTHETIC-ENTRY-RESULT.json',dict(passed=True,software_fixture=True,after=after,
        script_enable_requests=0,script_write_requests=0,
        summary=dict(native_entry={str(a):dict(position=fresh['snapshot'][port]['state']['native_position'],tolerance=25/65535)for a,port in[(1,'8081'),(3,'8088')]})))
    entry=put(root/'SYNTHETIC-ENTRY.json',dict(runtime_profile=profile,current_binding=core,
        owner_bundle=bundle_ref,result=result,software_fixture=True))
    recovery=reference(Path(previous['output'])/'transition/EXECUTION-CHECKS001.json')
    pins=None
    if role=='active':
        original=read(reference(selected/'LAUNCH-PINS.json'));original['recovery']=recovery
        pins=put(root/'LAUNCH-PINS.json',original)
    prepared=prepare_base(task=root/'task',output=root/'capture',profile_ref=profile,
        current_wrapper=wrapper,current_binding=core,execution_contract=phase,owner_bundle=bundle_ref,
        runtime_build=runtime,base_environment=base_env,entry_reference=entry,workspace=w,
        trial_id='SOFTWARE_'+role,launch_pins=pins)
    base=read(prepared);config=read(base['configuration']);task=Path(config['task_directory'])
    parent_data=read(reference(selected/'PARENT-CONFIG.json'))
    if role=='active':
        launch=read(parent_data['physical_launch']);launch['recovery_binding']=recovery
        parent_data['physical_launch']=put(task/'SYNTHETIC-LAUNCH.json',launch)
    else:
        review=read(parent_data['execution_review']);review['recovery_checks']=recovery
        parent_data['execution_review']=put(task/'SYNTHETIC-EXECUTION-REVIEW.json',review)
    parent=put(task/'PARENT-CONFIG.json',parent_data)
    extra={}
    if role=='active':
        timing=read(reference(w/'session1587-physical-task001/THREAD-TIMING-BINDING.json'))
        extra['thread_timing']=bind_timing(base['configuration'],timing['observer'],timing['qualification'])
        extra['controller_spawn']=put(task/'CONTROLLER-SPAWN003.json',dict(identity=dict(pid=1_000_000_701,start_ticks='1')))
    refs=[base['configuration'],parent]
    admission=put(task/'ROOT-ADMISSION001.json',dict(passed=True,software_fixture=True,hardware_admission=False,ingress_files=refs))
    execution=put(task/'EXECUTION.json',dict(task_configuration=base['configuration'],parent_config=parent,
        admission=admission,recovery_preparation=reference(Path(previous['output'])/'PREPARATION.json'),
        recovery_checks=recovery,physical_invocation=1_000_000,**extra))
    reader=prepare_entry(output=root/'reader',profile_ref=profile,current_wrapper=wrapper,current_binding=core,
        execution_contract=phase,owner_bundle=bundle_ref,runtime_build=runtime,base_environment=base_env,workspace=w)
    return put(root/'FIXTURE.json',dict(root=str(root),role=role,base=prepared,execution=execution,
        entry_preparation=reader,initial=after,software_fixture=True,hardware_admission=False))


def check_fixture(ref):
    fixture=read(ref);root=Path(fixture['root']);base=read(fixture['base']);config=read(base['configuration'])
    bundle=Path(config['owner_bundle']['path']).parent;task=Path(config['task_directory']);checks=[]
    import unloaded_task_context as context
    context.prepare_imports();context.configuration()
    def rejected(name,call,match):
        try:call()
        except (ValueError,FileNotFoundError)as error:
            if match not in str(error):raise
            checks.append(dict(name=name,rejected=True,reason=str(error)))
        else:raise AssertionError('Accepted invalid fixture: '+name)
    context.verify_entry(read(fixture['initial']))
    checks.append(dict(name='indirect_after_file_and_selected_entry',passed=True))
    initial=read(fixture['initial'])
    acquired=context.entry_snapshot(SimpleNamespace(fresh=lambda:copy.deepcopy(initial)),'preparation')
    assert acquired==initial
    checks.append(dict(name='complete_selected_entry_snapshot_path',passed=True,
                       software_fixture=True,no_live_read=True))
    held=read(config['runtime_profile'])['profile_id']==HELD_PROFILE_ID
    wrong=copy.deepcopy(read(fixture['initial']));wrong['snapshot']['8082']['state']['position']=-328.99126610741183-.034
    rejected('wrong_entry_geometry',lambda:context.verify_entry(wrong),'22..26'if held else'surface reserve')
    wrong=copy.deepcopy(read(fixture['initial']));wrong['snapshot']['8088']['state']['native_position']+=3*25/65535
    rejected('changed_native_anchor',lambda:context.verify_entry(wrong),'anchor changed')
    with patch.dict(os.environ,{'DM_UNLOADED_PROFILE_SHA256':'0'*64}):
        rejected('changed_environment_after_cached_context',context.configuration,'environment changed')
    for stage in('idle','trial'):
        rejected('software_'+stage,lambda s=stage:context.admit(s),'Software task')
    x=fixture['execution']
    with patch.object(sys,'argv',['check','--execution',x['path'],'--execution-sha256',x['sha256']]):
        execution=context.execution()
    assert execution['task_configuration']==base['configuration']
    checks.append(dict(name='final_execution_and_prepared_recovery_reference',passed=True))
    wrong_execution=read(x);wrong_execution['recovery_checks']=config['runtime_profile']
    wrong_ref=put(task/'WRONG-EXECUTION-RECOVERY.json',wrong_execution)
    with patch.object(context,'_execution',None),patch.object(sys,'argv',
            ['check','--execution',wrong_ref['path'],'--execution-sha256',wrong_ref['sha256']]):
        rejected('parent_and_outer_owner_different_recovery',context.execution,'different normal recovery')
    if config['role']=='active':
        expected=context.expected_parameters()['expected_parameters']
        assert len(expected)==60 and expected['timing_trace_file']==str(root/'capture/controller-timing.csv')
        checks.append(dict(name='selected_59_parameters_and_actual_trace_path',passed=True))
    stop=put(task/'OUTER-STOP001.json',dict(passed=True,software_fixture=True))
    aborted=dict(parent_exited=True,parent_returncode=None,owned=[],problem='synthetic Popen failure')
    context.bind_terminal(aborted)
    assert aborted['parent_started']is False and aborted['parent_spawn']is None and aborted['outer_stop']==stop
    checks.append(dict(name='pre_parent_failure_preserves_stop_and_result',passed=True))
    phantom=dict(pid=1_000_000_123,start_ticks='1',exited=True)
    spawn=put(task/'PARENT-SPAWN.json',phantom)
    normal=dict(parent_exited=True,parent_returncode=0,owned=[phantom]);context.bind_terminal(normal)
    assert normal['parent_started']and normal['parent_spawn']==spawn
    checks.append(dict(name='started_parent_exact_terminal_reference',passed=True))
    commands=[('run_'+config['role']+'.py',"Software task has no hardware admission")]
    if config['role']=='active':commands.append(('launch_idle.py','Software task has no hardware admission'))
    for name,message in commands:
        result=subprocess.run(['/usr/bin/python3','-B',str(bundle/name)],env=dict(os.environ),capture_output=True,text=True,timeout=10)
        assert result.returncode!=0 and message in result.stderr,result.stderr
        checks.append(dict(name=name+'_refuses_before_ROS',passed=True,returncode=result.returncode))
    entry=read(fixture['entry_preparation'])
    result=subprocess.run(entry['command'],env=read(entry['environment']),capture_output=True,text=True,timeout=10)
    assert result.returncode!=0 and 'Software entry cannot read the physical rig'in result.stderr,result.stderr
    checks.append(dict(name='paired_reader_refuses_software_before_ROS',passed=True,returncode=result.returncode))
    from run_unloaded_task import run
    rejected('outer_owner_refuses_software',lambda:run(base['configuration'],'trial',x),'Software task owner cannot execute')
    assert not list(task.glob('*GUARD-INTENT.json'))and not(root/'capture').exists()
    return put(root/'COMPONENT-REVIEW.json',dict(passed=True,checks=checks,hardware_admission=False,
        fixture=ref,source=reference(__file__),no_ROS_initialization=True,no_core_transition=True,
        no_controller_start=True,no_motion_source=True))


def check_entry(ref):
    fixture=read(ref);prepared=read(fixture['entry_preparation']);c=read(prepared['configuration'])
    bundle=Path(c['owner_bundle']['path']).parent
    sys.path[:0]=[str(bundle),c['supervisor']]
    import disabled_entry_reference as reader
    import free_motion_entry_reference as summarizer
    from unloaded_entry_owner import entry_geometry
    geometry=entry_geometry()
    initial=read(fixture['initial']);snapshot=initial['snapshot'];rows=[];wire=[]
    origins={a:snapshot[p]['state']['position']for a,p in[(1,'8081'),(3,'8088')]}
    output_values={}
    for index in range(32):
        at=1_000_000_000+index*50_000_000;row=dict(index=index,axes={})
        for axis,port in [(1,'8081'),(2,'8082'),(3,'8088')]:
            state=snapshot[port]['state'];code=round((state['native_position']+12.5)*65535/25)
            wire.append(dict(kind='RX',id=0,ns=at+2_000_000,data=list(bytes([axis,code>>8,code&255,0x7f,0xf7,0xff,25,25]))))
            if axis==2:continue
            ops=[];joins=[]
            for j,address in enumerate((80,81)):
                value=state['position']+(.003 if address==81 else 0)
                raw=struct.unpack('<I',struct.pack('<f',value))[0];value=struct.unpack('<f',struct.pack('<I',raw))[0]
                if address==81:output_values[str(axis)]=value
                ops.append(dict(address=address,operation_id=2*index+j+1,raw=raw,value=value,
                    polls=[dict(reply=dict(success=True,state=1,address=address,message='fresh register readback',raw_value=raw))]))
                tx=at+(1+2*j)*1_000_000;rx=at+(2+2*j)*1_000_000
                wire.extend([dict(kind='TX',id=2047,ns=tx,data=[axis,0,51,address,0,0,0,0]),
                             dict(kind='RX',id=0,ns=rx,data=list(bytes([axis,0,51,address])+struct.pack('<I',raw)))])
                joins.append(dict(address=address,tx=tx,rx=rx))
            row['axes'][str(axis)]=dict(operations=ops,raw_joins=joins)
            assert reader.paired_raw_joins(wire,axis,ops,at,at+10_000_000)==joins
        rows.append(row)
    summary=summarizer.summarize_current_geometry(rows,origins,snapshot,wire,reader.summarize)
    assert len(summary['current_geometry_checks'])==64
    assert all(v['position']==output_values[a]and v['tolerance']==25/65535 for a,v in summary['native_entry'].items())
    checks=[dict(name='all_32_paired_reads_64_raw_joins_and_role_geometry',passed=True,travel=geometry.TRAVEL),
            dict(name='output81_reference_remains_distinct_from_native80',passed=True)]
    def rejected(name,rr=rows,ss=snapshot,ww=wire):
        try:summarizer.summarize_current_geometry(rr,origins,ss,ww,reader.summarize)
        except ValueError as error:checks.append(dict(name=name,rejected=True,reason=str(error)))
        else:raise AssertionError('Invalid entry accepted: '+name)
    wrong=copy.deepcopy(snapshot);wrong['8082']['state']['position']=-328.99126610741183-.034
    rejected('wrong_selected_entry_geometry',ss=wrong)
    wrong=copy.deepcopy(rows);wrong[0]['axes']['1']['raw_joins'][0]['tx']+=2_000_000
    rejected('reversed_native80_raw_join',rr=wrong)
    rejected('missing_third_axis_disabled_raw',ww=[r for r in wire if r['data'][0]!=2])
    wrong=copy.deepcopy(rows);op=wrong[-1]['axes']['1']['operations'][1]
    op['value']=struct.unpack('<f',struct.pack('<f',op['value']+.01))[0]
    op['raw']=struct.unpack('<I',struct.pack('<f',op['value']))[0];op['polls'][-1]['reply']['raw_value']=op['raw']
    rejected('unstable_output81',rr=wrong)
    assert reader.request_fields(3)==dict(kind=3,write=False,addresses=[80,81])
    for kind in(0,1,2,6):
        try:reader.request_fields(kind)
        except ValueError:pass
        else:raise AssertionError('Non-read request accepted')
    checks.append(dict(name='original_read_only_request_whitelist',passed=True))
    return put(Path(fixture['root'])/'ENTRY-REVIEW.json',dict(passed=True,checks=checks,software_fixture=True,
        source=reference(__file__),no_ROS_initialization=True,no_hardware_requests=True,
        scope='Synthetic raw/float samples exercise unchanged retained reader and current role-specific geometry'))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check');parser.add_argument('--check-sha256')
    parser.add_argument('--entry',action='store_true')
    args=parser.parse_args()
    call=check_entry if args.entry else check_fixture
    print(json.dumps(call(dict(path=args.check,sha256=args.check_sha256))),flush=True)
