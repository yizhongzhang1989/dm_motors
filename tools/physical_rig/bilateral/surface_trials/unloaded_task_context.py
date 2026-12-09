"""Frozen per-task bindings for IDLE launch and the existing outer STOP owner.

The base task exists before passive recovery is prepared. Final execution data
is supplied by an exact CLI reference after preparation, avoiding an environment
hash cycle. Loading this module performs no hardware or process operations.
"""
import argparse
import hashlib
import importlib
import json
import math
import os
from pathlib import Path
import sys
import time

from unloaded_runtime_context import read,checked,environment_reference,PROFILE_ID,HELD_PROFILE_ID,BOUNDED_RETURN_ID,COMPLETE_K200_ID, COMPLETE_K200_IDS, COMPLETE_K200_CAUSAL_ID

_bound=None
_execution=None


def file_reference(path):
    p=Path(path).resolve()
    return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def environment_recipe(base,profile_ref,task_ref,launch_pins=None):
    expected={k:v for k,v in base.items()if not k.startswith('DM_UNLOADED_')}
    for kind,item in [('PROFILE',profile_ref),('TASK_CONFIG',task_ref)]+([('LAUNCH_PINS',launch_pins)]if launch_pins else[]):
        checked(item);expected['DM_UNLOADED_'+kind]=item['path'];expected['DM_UNLOADED_'+kind+'_SHA256']=item['sha256']
    return expected


def reference():return environment_reference('TASK_CONFIG')


def configuration():
    global _bound
    ref=reference();checked(ref)
    if _bound is not None:
        if _bound[0]!=ref:raise ValueError('Task context changed within one process')
        if _bound[2]!=dict(os.environ):raise ValueError('Task environment changed within one process')
        return _bound[1]
    c=read(ref)
    if c['schema']!=1 or c['runtime_profile']!=environment_reference('PROFILE'):
        raise ValueError('Exact unloaded task/profile binding required')
    profile=read(c['runtime_profile'])
    if c['role']!=profile['role']or c['role']not in('active','passive'):
        raise ValueError('Task role differs from its profile')
    for key in ('current_wrapper','current_binding','execution_contract','runtime_build','owner_bundle','base_environment','entry_reference'):
        checked(c[key])
    for item in read(c['owner_bundle'])['files']:checked(item)
    for item in c['supervisor_files']:checked(item)
    expected_supervisor=Path(c['runtime_build']['path']).parent/c['role']/'supervisor'
    if Path(c['supervisor'])!=expected_supervisor:
        raise ValueError('Supervisor path differs from selected runtime')
    if type(c['hardware_admission'])is not bool or not c['trial_id']:
        raise ValueError('Explicit task scope and identity required')
    for key in ('workspace','task_directory','supervisor','output_directory'):
        if not Path(c[key]).is_absolute():raise ValueError('Absolute task paths required')
    expected=environment_recipe(read(c['base_environment']),c['runtime_profile'],ref,c.get('launch_pins'))
    if (c['role']=='active')!=bool(c.get('launch_pins')):raise ValueError('Role and launch pins differ')
    if dict(os.environ)!=expected:raise ValueError('Actual task environment differs from its immutable recipe')
    if expected.get('ROS_DOMAIN_ID')!='0' or expected.get('ROS_LOCALHOST_ONLY')!='0' or expected.get('LD_PRELOAD'):
        raise ValueError('Physical domain0/local0 without observer preload required')
    entry=read(c['entry_reference'])
    if (entry['runtime_profile']!=c['runtime_profile']or entry['current_binding']!=c['current_binding']
            or entry['owner_bundle']!=c['owner_bundle']):
        raise ValueError('Entry observation belongs to another task/core')
    result=read(entry['result'])
    if (result.get('passed')is not True or result['script_enable_requests']!=0 or result['script_write_requests']!=0):
        raise ValueError('Passed independent read-only entry observation required')
    checked(result['after'])
    if c['hardware_admission']and (entry.get('software_fixture')or profile.get('provenance',{}).get('software_fixture')):
        raise ValueError('Software entry/profile cannot admit hardware')
    if c['hardware_admission']:
        reader=Path(c['owner_bundle']['path']).parent/'disabled_entry_reference.py'
        acquisition=read(entry['configuration'])
        if (result['source']!=file_reference(reader)or result['validator']!=acquisition['validator']
                or acquisition['current_binding']!=c['current_binding']or acquisition['runtime_profile']!=c['runtime_profile']
                or acquisition['hardware_admission']is not True or result['immutable_before_enable']is not True
                or len(result['rows'])!=32 or result['script_read_requests']!=64
                or result.get('problem')is not None or result.get('after_error')is not None):
            raise ValueError('Actual fixed paired32 entry acquisition not established')
    c=dict(c,profile=profile,phase=read(c['execution_contract']),entry=entry,entry_result=result)
    _bound=(ref,c,dict(os.environ));return c


def prepare_imports():
    c=configuration();w=Path(c['workspace'])
    sys.path[:0]=[c['supervisor'],str(w),str(w.parent),str(Path(__file__).parent)]


def task_directory():return Path(configuration()['task_directory'])
def workspace():return Path(configuration()['workspace'])
def supervisor():return Path(configuration()['supervisor'])
def output_directory():return Path(configuration()['output_directory'])
def environment_path():return task_directory()/'environment.json'
def phase_deadline():return configuration()['phase']['phase_deadline']
def trial_id():return configuration()['trial_id']


def current_wrapper():
    c=configuration();p=Path(c['current_wrapper']['path']);sys.path.insert(0,str(p.parent))
    value=importlib.import_module(p.stem)
    if Path(value.__file__).resolve()!=p.resolve()or value.D!=read(c['current_binding']):
        raise ValueError('Selected live wrapper/core differs')
    return value


def expected_parameters():
    c=configuration()
    if c['role']!='active':raise ValueError('Passive tasks cannot launch a research controller')
    from unloaded_runtime_context import profile
    p=profile()
    return dict(passed=True,selected=p['parameter_reference'],
        expected_parameters=dict(p['parameters'],timing_trace_file=str(output_directory()/'controller-timing.csv')))


def parent_recovery(parent,role):
    return (read(parent['physical_launch'])['recovery_binding']if role=='active'
            else read(parent['execution_review'])['recovery_checks'])


def execution():
    global _execution
    configuration()
    if _execution is not None:return _execution
    parser=argparse.ArgumentParser()
    parser.add_argument('--execution',required=True);parser.add_argument('--execution-sha256',required=True)
    args=parser.parse_args()
    ref=dict(path=args.execution,sha256=args.execution_sha256)
    x=read(ref);c=configuration()
    if x['task_configuration']!=reference():raise ValueError('Execution belongs to another base task')
    if type(x['physical_invocation'])is not int or x['physical_invocation']<=0:
        raise ValueError('Positive physical invocation identity required')
    for key in ('parent_config','admission','recovery_preparation','recovery_checks'):
        checked(x[key])
    if Path(x['parent_config']['path'])!=task_directory()/'PARENT-CONFIG.json':
        raise ValueError('Execution parent path differs')
    if parent_recovery(read(x['parent_config']),c['role'])!=x['recovery_checks']:
        raise ValueError('Parent and outer owner prepared different normal recovery')
    recovery=read(x['recovery_preparation']);rc=read(recovery['configuration']);checks=read(x['recovery_checks'])
    if (rc['purpose']!='restoration' or rc['runtime_profile']!=c['runtime_profile']
            or rc['current_binding']!=c['current_binding']or checks['plan']!=recovery['plan']
            or checks['bindings']!=recovery['bindings']):raise ValueError('Wrong prepared normal recovery')
    if c['hardware_admission']and (checks['passed']is not True or rc['hardware_admission']is not True):
        raise ValueError('Normal hardware recovery not prepared')
    if c['role']=='active':
        if x['controller_spawn']!=file_reference(task_directory()/'CONTROLLER-SPAWN003.json')or x['thread_timing']!=file_reference(task_directory()/'THREAD-TIMING-BINDING.json'):
            raise ValueError('Actual controller/timing observation belongs to another task')
    if x['admission']!=file_reference(task_directory()/'ROOT-ADMISSION001.json'):
        raise ValueError('Final admission path differs')
    admission=read(x['admission'])
    if admission.get('passed')is not True:raise ValueError('Exact final task preparation has not passed')
    for item in admission['ingress_files']:checked(item)
    if x['parent_config']not in admission['ingress_files']or reference()not in admission['ingress_files']:
        raise ValueError('Task admission omits current parent or base task')
    _execution=dict(x,reference=ref);return _execution


def admit(stage):
    c=configuration();phase=c['phase']
    if c['hardware_admission']is not True or phase.get('hardware_admission')is not True:
        raise ValueError('Software task has no hardware admission')
    if stage not in('idle','trial'):raise ValueError('Unknown task stage')
    if (task_directory()/'ABORT-GUARD-INTENT.json').exists():raise ValueError('Aborted preparation cannot start another stage')
    reserve=170. if stage=='idle'else 150.
    if not math.isfinite(phase['phase_deadline'])or time.monotonic()+reserve>=phase['phase_deadline']or Path(phase['closed_marker']).exists():
        raise ValueError('Closed/expired task cannot start another stage')
    if stage=='idle'and c['role']!='active':raise ValueError('Passive task cannot start IDLE controller')
    if stage=='trial':execution()
    with (task_directory()/(stage.upper()+'-GUARD-INTENT.json')).open('x')as stream:
        json.dump(dict(at=time.monotonic(),stage=stage,task=reference(),maximum_calls=1,automatic_retry=False),stream)


def verify_paired_baseline(initial,profile):
    """Keep the passive reference in the same admission path as live entry.

    Comparing only with the most recent paired-register read permits successive
    small drifts away from the passive baseline. Use its original measured
    native medians as well; never adjust either origin to the new observation.
    This function reads evidence files only and does not import a live wrapper.
    """
    baseline_ref=profile.get('provenance',{}).get('passive')
    if not baseline_ref:raise ValueError('Active unloaded task requires its qualified passive baseline')
    baseline=read(baseline_ref)
    if (baseline.get('passed')is not True or baseline.get('baseline_eligible')is not True
            or baseline.get('pose_return',{}).get('passed')is not True
            or baseline.get('profile_id')!=profile['profile_id']):
        raise ValueError('Paired passive baseline is unqualified or uses another profile')
    axes={}
    for axis,port in [('1','8081'),('3','8088')]:
        state=initial['snapshot'][port]['state']
        origin=baseline['pose_return']['axes'][axis]['initial_native_median']
        current=state['native_position'];limit=2*25/65535
        if not math.isfinite(origin)or not math.isfinite(current):
            raise ValueError('Paired baseline/native pose must be finite')
        disabled=(state['phase']==state['status']==0 and not state['target_active']and not state['active_source'])
        error=current-origin
        if not disabled or abs(error)>limit+1e-12:
            raise ValueError('Actual disabled pose differs from the original paired passive baseline')
        axes[axis]=dict(initial_native=origin,current_native=current,error_rad=error,limit_rad=limit)
    return dict(passed=True,baseline=baseline_ref,axes=axes,no_fitted_origin_or_time=True)


def verify_entry(initial):
    c=configuration()
    name='loaded_witnessed_cycle'if c['role']=='active'else'passive_current_input_p82_cycle26'
    geometry=importlib.import_module(name)
    positions={a:initial['snapshot'][port]['state']['position']for a,port in[(1,'8081'),(2,'8082'),(3,'8088')]}
    geometry.entry(positions)
    prior=read(c['entry_result']['after'])['snapshot']
    for port in('8081','8082','8088'):
        s=initial['snapshot'][port]['state'];old=prior[port]['state']
        if (s['phase']!=0 or s['status']!=0 or s['active_source']or s['target_active']
                or abs(s['position']-old['position'])>2*25/65535
                or abs(s['native_position']-old['native_position'])>2*25/65535):
            raise ValueError('Independent disabled entry anchor changed')
    native=initial['snapshot']['8088']['state']['native_position']
    if abs(native-(c['profile']['anchor']*25/65535-12.5))>2*25/65535:
        raise ValueError('C source anchor changed')
    if c['role']=='active':
        if c['profile']['profile_id'] in (PROFILE_ID,BOUNDED_RETURN_ID):
            verify_paired_baseline(initial,c['profile'])
        elif c['profile']['profile_id'] in (HELD_PROFILE_ID, *COMPLETE_K200_IDS):
            verify_loaded_entry(initial,c['profile'])
        else:
            raise ValueError('Unselected active entry policy')
    return True


def entry_snapshot(wrapper, stage):
    """Use bounded coherent reads for the explicit static contact policies."""
    if stage not in ('preparation', 'trial'):
        raise ValueError('Unknown entry snapshot stage')
    c=configuration()
    from static_held_entry import POLICIES
    if (c['role']=='active' and c['profile']['profile_id'] in POLICIES
            and c['profile'].get('provenance',{}).get('entry_policy')==POLICIES[c['profile']['profile_id']]):
        from coherent_entry_snapshot import acquire
        return acquire(wrapper.fresh,verify_entry,
                       task_directory()/(stage.upper()+'-ENTRY-ACQUISITION'))
    initial=wrapper.fresh();verify_entry(initial)
    return initial


def verify_loaded_entry(initial,profile):
    """Select only the prospectively declared contact entry policy."""
    policy=profile.get('provenance',{}).get('entry_policy')
    if policy is None:
        return verify_directional_entry(initial,profile)
    from static_held_entry import POLICIES,verify
    if policy!=POLICIES.get(profile.get('profile_id')):raise ValueError('Unselected contact entry policy')
    return verify(initial,profile)


def verify_directional_entry(initial,profile):
    """Retain the original positive passive return and its unchanged pose gate."""
    from directional_return_entry import check_entry
    ref=profile.get('provenance',{}).get('directional_reference')
    if not ref:raise ValueError('Direct-loaded entry requires its qualified directional return')
    value=read(ref)
    evidence=value.get('evidence')
    required={'samples','raw_geometry','physical','hardware','profile','helper'}
    if not evidence or not required.issubset(evidence):
        raise ValueError('Directional return lacks pinned original evidence')
    for item in evidence.values():checked(item)
    # fresh() supplies checked_at in normal use. Never substitute the time of
    # an older pose witness for the actual current sample.
    return check_entry(initial,value)


def motion_intent(command,initial,parent_config):
    c=configuration();x=execution()
    return dict(at=time.monotonic(),trial=trial_id(),this_invocation=x['physical_invocation'],
        prior_motion_invocations=x['physical_invocation']-1,maximum_invocations=1,command=command,
        parent_config=parent_config,current_binding=c['current_binding'],recovery=x['recovery_checks'],
        runtime_profile=c['runtime_profile'],initial=initial,no_automatic_retry=True)


def bind_terminal(result):
    c=configuration();d=task_directory()
    recorded=(d/'PARENT-SPAWN.json').exists()
    result.update(runtime_profile=c['runtime_profile'],parent_started=recorded or result.get('parent_returncode')is not None,
                  parent_spawn=file_reference(d/'PARENT-SPAWN.json')if recorded else None,
                  outer_stop=file_reference(d/'OUTER-STOP001.json'),current_binding=c['current_binding'],
                  task_configuration=reference())
    return result
