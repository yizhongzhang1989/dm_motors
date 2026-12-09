"""Offline passive entry integration; only the live wrapper observation is mocked.

The generated wrapper unconditionally raises if actually imported. There is no
production bypass flag and no ROS initialization or motion function is called.
"""
import copy
import csv
import importlib
import json
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace
from unittest.mock import patch

from bind_unloaded_passive import specification, finalize
from build_unloaded_runtime import reference
from prepare_unloaded_profile import prepare, put, task_environment, retained_parser_evidence
from unloaded_runtime_context import read


def fixture(root,runtime,old_task,active_fixture,environment,installation,parameters,*,sources=None):
    import free_burden_start_reverse26 as source
    native_c=52951*source.POSITION_BIN-12.5
    profile=prepare(output=root/'profile',role='passive',task_id='software_fixture_passive',
        positions={1:6.465672016143799,2:source.UPPER-.2,3:native_c},native_C=native_c,
        parameter_reference=reference(parameters),installation=installation,
        provenance=dict(software_fixture=True,actual_hardware_snapshot=False),sources=sources)
    env=task_environment(environment,profile)
    env_ref=put(root/'ENVIRONMENT.json',env)
    active=read(reference(active_fixture/'SPEC.json'));obs=active['observations']
    snapshot=read(obs['snapshot'])
    spec=specification(task=root,runtime=runtime,profile_ref=profile,
        template=reference(old_task/'PARENT-CONFIG.json'),snapshot_ref=obs['snapshot'],
        source_environment=env_ref,native_entry=obs['native_entry'],output=root/'capture',
        session='offline_passive_fixture')
    c=read(spec);old_review=read(reference(old_task/'EXECUTION-REVIEW001.json'))
    evidence=put(root/'FIXTURE.json',dict(software_fixture=True,hardware_admission=False))
    compatibility=put(root/'COMPATIBILITY.json',dict(passed=True,physical_software=c['software'],
        qualified_original_files=[evidence],software_fixture=True,hardware_admission=False))
    recovery_plan=put(root/'RECOVERY-PLAN.json',dict(task_plan=spec,software_fixture=True))
    recovery=put(root/'RECOVERY-CHECKS.json',dict(passed=True,software_fixture=True,
        transition_source=installation['recovery_source'],tests=evidence,bindings=evidence,plan=recovery_plan))
    preflight=retained_parser_evidence(profile_ref=profile,original_preflight=old_review['source_plan_preflight'],
        checker=reference(runtime/'supervisor/source_plan_preflight.py'),output=root/'PARSER-EVIDENCE.json',environment=env)
    wrapper=root/'offline_fixture_wrapper.py'
    wrapper.write_text("raise RuntimeError('Software fixture cannot access a live core or hardware')\n")
    wrapper_ref=reference(wrapper)
    core=copy.deepcopy(old_review['core'])
    for index,item in enumerate(core):
        item.update(pid=1_000_100_000+index,start_ticks='1')
    broker=read(obs['broker_parameters']);broker['fixed_c_endpoint_plan_sha256']=c['plan']['sha256']
    broker_ref=put(root/'BROKER-PARAMETERS.json',dict(actual_parameters=broker,software_fixture=True))
    data=dict(core=core,epoch=c['bus_identity']['epoch'],broker_parameter_snapshot=broker_ref,
        tokens={x['name']:x['token']for x in c['bus_identity']['clients']})
    fresh=dict(snapshot={port:dict(state=snapshot['states'][a])for a,port in [('1','8081'),('2','8082'),('3','8088')]})
    fresh['snapshot']['8084']=dict(state=snapshot['controllers']['legacy'])
    current=dict(core=core,current_wrapper=wrapper_ref,current_binding=evidence,manifest=evidence)
    config=finalize(task=root,spec_ref=spec,recovery_checks=recovery,compatibility=compatibility,
        qualifications={k:old_review[k]for k in('normal_qualification','fault_qualification','window_qualification')},
        current=current,root_scripts=[wrapper_ref],actual_owner=wrapper_ref,
        preparation_deadline=time.monotonic()+300,source_plan_preflight=preflight)
    test_spec=dict(root=str(root),runtime=str(runtime),config=config,profile=profile,environment=env_ref,
        wrapper_data=data,wrapper_fresh=fresh,wrapper=wrapper_ref,software_fixture=True)
    put(root/'SPEC.json',test_spec)
    return test_spec


def check_fixture(spec):
    root=Path(spec['root']);runtime=Path(spec['runtime']);sys.path.insert(0,str(runtime/'supervisor'))
    import physical_passive_scope as scope
    import passive_reference_monitor as monitor
    # Actual import of this file must fail before any hardware action.
    sys.path.insert(0,str(root));name=Path(spec['wrapper']['path']).stem
    try:importlib.import_module(name)
    except RuntimeError as error:
        assert str(error)=='Software fixture cannot access a live core or hardware'
    else:raise AssertionError('Fixture wrapper is executable')
    checks=[dict(name='unmocked_wrapper_rejected',passed=True)]
    data=spec['wrapper_data'];fresh=spec['wrapper_fresh']
    wrapper=SimpleNamespace(__file__=spec['wrapper']['path'],D=data,fresh=lambda:copy.deepcopy(fresh))
    actual_import=importlib.import_module
    def observe(module):
        return wrapper if module==name else actual_import(module)
    def rejected(name,call,reason):
        try:call()
        except ValueError as error:
            if reason not in str(error):raise
            checks.append(dict(name=name,rejected=True,reason=str(error)))
        else:raise AssertionError('Invalid passive fixture accepted: '+name)
    with patch.object(scope.importlib,'import_module',observe):
        config=monitor.load_config(spec['config']['path'])
        checks.append(dict(name='full_passive_parent_monitor_entry',passed=True))
        from passive_reference_contract import PassiveReferenceContract
        def firewall(bounds):
            value=PassiveReferenceContract({int(k):v for k,v in config['origins'].items()},
                config['c_source'],config['a_source'],config['stop_sources'],
                config['bus_identity']['epoch'],bounds,10.)
            value.enabled=10.;value.go=10.1
            return value
        guard=firewall(config['c_position_codes']);frames=[];targets=[]
        with Path(config['plan']['path']).open()as stream:
            for index,row in enumerate(csv.DictReader(stream)):
                # MIT command fields are nonnegative scaled integers, truncated.
                p=int((float(row['position'])+12.5)*65535/25)
                v=int((float(row['velocity'])+50)*4095/100)
                kp=int(float(row['kp'])*4095/500);kd=int(float(row['kd'])*4095/5)
                ff=int((float(row['torque'])+10)*4095/20)
                wire_data=[p>>8,p&255,v>>4,((v&15)<<4)|(kp>>8),kp&255,kd>>4,((kd&15)<<4)|(ff>>8),ff&255]
                frame=dict(length=8,fd=False,error=False,extended=False,rtr=False,can_id=3,
                    received_steady=10_100_000_000+index*2_000_000,data=wire_data)
                guard.wire(frame,frame['received_steady']*1e-9+.001)
                frames.append(frame);targets.append(float(row['position']))
        assert len(frames)==13001
        checks.append(dict(name='all_source_rows_pass_actual_wire_firewall',passed=True,rows=len(frames)))
        for side,code in [('below',config['c_position_codes'][0]-1),('above',config['c_position_codes'][1]+1)]:
            frame=copy.deepcopy(frames[-1]);frame['data'][:2]=[code>>8,code&255]
            rejected('wire_position_'+side,lambda f=frame:guard.wire(f,f['received_steady']*1e-9+.001),
                'C wire loading gains/envelope changed')
        old_bounds=[round((v+12.5)/(25/65535))for v in(min(targets),max(targets))]
        # A setup-return leg can make the minimum occur after the first row.
        # Exercise the actual lower boundary, not a presumed trajectory shape.
        minimum_frame=frames[min(range(len(targets)),key=targets.__getitem__)]
        if old_bounds[0]>config['c_position_codes'][0]:
            rejected('regression_old_rounded_envelope_rejects_valid_minimum',lambda:firewall(old_bounds).wire(
                minimum_frame,minimum_frame['received_steady']*1e-9+.001),'C wire loading gains/envelope changed')
        else:
            # Half-code rounding depends on the selected minimum's parity.
            # This retained directional plan need not reproduce the v4 bug.
            checks.append(dict(name='legacy_rounding_failure_not_present_at_this_minimum',
                               rounding_failure_exercised=False,old_bounds=old_bounds,
                               selected_bounds=config['c_position_codes']))
        state=fresh['snapshot']['8082']['state'];old=state['position'];state['position']+=.01
        rejected('changed_disabled_position',lambda:scope.validate(config),'Fresh disabled entry/geometry changed')
        state['position']=old
        data['epoch']+=1
        rejected('changed_core_epoch',lambda:scope.validate(config),'core changed')
        data['epoch']-=1
        bad=copy.deepcopy(config);bad['origins']['1']+=.01
        rejected('changed_task_spec',lambda:scope.validate(bad),'immutable task specification differs')
        with patch.dict(os.environ,DM_UNLOADED_PROFILE_SHA256='0'*64):
            rejected('changed_environment',lambda:scope.validate(config),'exact environment differs')
        review=read(config['execution_review']);review['preparation_deadline']=time.monotonic()-1
        bad=copy.deepcopy(config);bad['execution_review']=put(root/'EXPIRED-REVIEW.json',review)
        rejected('expired_preparation',lambda:scope.validate(bad),'Expired/unreviewed')
        review=read(config['execution_review']);recovery=read(review['recovery_checks'])
        recovery['plan']=put(root/'WRONG-RECOVERY-PLAN.json',dict(task_plan=spec['profile']))
        review['recovery_checks']=put(root/'WRONG-RECOVERY-CHECKS.json',recovery)
        bad=copy.deepcopy(config);bad['execution_review']=put(root/'WRONG-RECOVERY-REVIEW.json',review)
        rejected('cross_task_recovery',lambda:scope.validate(bad),'Recovery task specification differs')
    return dict(passed=True,checks=checks,hardware_admission=False,no_ros_or_motor_io=True,
        mocked_boundary='live wrapper module observation only; unmocked wrapper refuses execution',config=spec['config'])


if __name__=='__main__':
    print(json.dumps(check_fixture(json.loads(Path(sys.argv[1]).read_text())),allow_nan=False))
