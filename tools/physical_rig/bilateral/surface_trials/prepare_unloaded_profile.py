"""Create immutable task data for stable unloaded runtime sources; no actuation."""
import csv
import json
from pathlib import Path
import subprocess
import free_burden_start_reverse26 as source
from build_unloaded_runtime import reference
from unloaded_runtime_context import checked, read, profile_scope, PARAMETER_HASHES, PROGRAM_HASHES, HELD_PROFILE_ID, BOUNDED_RETURN_ID, BOUNDED_RETURN_PROGRAM_SHA, COMPLETE_K200_ID, COMPLETE_K200_IDS, COMPLETE_K200_CAUSAL_ID, COMPLETE_K200_CAUSAL_IDS, BOUNDED_PROGRAMS
from unloaded_runtime_context import validate_controller


def put(path,value):
    with Path(path).open('x') as stream:
        json.dump(value,stream,indent=2,allow_nan=False)
        stream.write('\n')
    return reference(path)


def prepare(*,output,role,task_id,positions,native_C,parameter_reference,installation,provenance,sources=None):
    output=Path(output)
    if output.exists() or role not in ('active','passive') or not task_id:
        raise ValueError('New task directory and explicit active/passive role required')
    if parameter_reference['sha256'] not in PARAMETER_HASHES:
        raise ValueError('Only the frozen unloaded parameter selections are supported')
    parameters=read(parameter_reference)
    if role=='passive' and (parameters['local_damping'],parameters['coupling_damping'])!=(.8,.35):
        raise ValueError('Passive baseline must match the frozen baseline selection')
    selected,geometry_source=(source,source) if sources is None else sources
    profile_id=getattr(selected,'PROFILE_ID',selected.PROTOCOL)
    geometry=geometry_source.entry(positions)
    scope=dict(profile_id=profile_id,role=role,parameter_reference=parameter_reference,
               source_profile=reference(Path(selected.__file__)),
               source_geometry=reference(Path(geometry_source.__file__)),clearance=geometry['clearance'])
    protocol,face=profile_scope(scope)
    if (selected.PROTOCOL,selected.FACE)!=(protocol,face):raise ValueError('Source protocol selection differs')
    if role=='passive' and min(positions[2]-source.LOWER,source.UPPER-positions[2])<.15+2*source.POSITION_BIN:
        raise ValueError('Passive stationary B reserve missing')
    anchor=round((native_C+12.5)/source.POSITION_BIN)
    if abs(anchor*source.POSITION_BIN-12.5-native_C)>1e-9:
        raise ValueError('Actual compact native C code required')
    output.mkdir(parents=True)
    plan=output/'C-plan.csv'
    with plan.open('x') as stream:
        fields=['time','axis','position','velocity','kp','kd','torque']
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
        for i in range(13001):
            target=selected.target_at(i,anchor,geometry['clearance'])
            writer.writerow(dict(time=i/500.,axis=3,**{k:target[k]for k in fields[2:]}))
    plan_ref=reference(plan)
    parser=installation['parser'];checked(parser)
    if parser['sha256']!='a55546a881c45ef3f705c559f4f671831c9e69ab611f67b24c756bf34b24e471':
        raise ValueError('Unselected retained source parser')
    command=[parser['path'],str(plan)];run=subprocess.run(command,capture_output=True,text=True,timeout=10)
    report=put(output/'PARSER-RUN.json',dict(command=command,returncode=run.returncode,stdout=run.stdout,stderr=run.stderr))
    expected=dict(passed=True,rows=13001,duration=26,axis=3)
    if run.returncode or json.loads(run.stdout)!=expected:raise ValueError('Actual retained parser rejected the plan')
    value=dict(schema=1,profile_id=profile_id,role=role,task_id=task_id,
               anchor=anchor,clearance=geometry['clearance'],plan=plan_ref,
               parameter_reference=parameter_reference,source_profile=scope['source_profile'],source_geometry=scope['source_geometry'],
               provenance=provenance,hardware_admission=False)
    if profile_id in BOUNDED_PROGRAMS:
        bundle = read(installation['source_bundle'])
        if bundle['source_binary']['sha256'] != BOUNDED_PROGRAMS[profile_id]:
            raise ValueError('Exact bounded return source bundle required')
        checked(bundle['source_binary'])
        value['source_bundle'] = installation['source_bundle']
    if role=='active':
        for key in ('node_source','node_software','controller','recorder_entry','recorder_pins','recorder_review','recorder'):
            checked(installation[key]);value[key]=installation[key]
        validate_controller(value)
        model=dict(parameters=parameters,plan=plan_ref,parameter_reference=parameter_reference,protocol=protocol,
                   profile_id=profile_id,release_face=face,positions=positions,native_C=native_C,
                   anchor=anchor,geometry=geometry,source_gains=dict(P_code=selected.P_CODE,D_code=selected.D_CODE),source_profile=value['source_profile'],
                   scope=('Fixed26s direct-loaded release; actual contact/held input/release remain unproven; no full-cycle credit'
                          if profile_id==HELD_PROFILE_ID else
                          'Fixed26s K200 contact, unloading, full free-following and moving release; all physical performance remains unproven'
                          if profile_id==COMPLETE_K200_ID else
                          'Causal25.55..25.9s K200 withdrawal after the full free-following window; unchanged26s latest fallback and all performance unproven'
                          if profile_id in COMPLETE_K200_CAUSAL_IDS else
                          'Fixed unloaded startup/steady/stop-and-reverse capture; no contact or direct-loaded release credit'),
                   hardware_admission=False)
        if profile_id in BOUNDED_PROGRAMS:
            model['source_gains'] = dict(P_schedule=geometry['source_gain_schedule'],D_code=selected.D_CODE)
            model['source_bundle'] = value['source_bundle']
        value['model_selection']=put(output/'MODEL-SELECTION.json',model)
        value['model_audit']=put(output/'MODEL-AUDIT.json',dict(audit_passed=True,model_selection=value['model_selection'],
                   plan=plan_ref,parser=report,source_profile=value['source_profile'],source_rows=13001,
                   scope='Declared finite source geometry and exact selected parameters; no plant-performance prediction',hardware_admission=False))
    profile_ref=put(output/'PROFILE.json',value)
    put(output/'RESTORATION-TASK.json',dict(passed=True,task_id=task_id,runtime_profile=profile_ref,
                                         selected_plan=plan_ref,role=role,hardware_admission=False))
    return profile_ref


def task_environment(base,profile_ref,launch_pins=None):
    checked(profile_ref)
    env=dict(base,DM_UNLOADED_PROFILE=profile_ref['path'],DM_UNLOADED_PROFILE_SHA256=profile_ref['sha256'])
    for key in ('DM_UNLOADED_LAUNCH_PINS','DM_UNLOADED_LAUNCH_PINS_SHA256'):env.pop(key,None)
    if launch_pins is not None:
        checked(launch_pins)
        env.update(DM_UNLOADED_LAUNCH_PINS=launch_pins['path'],DM_UNLOADED_LAUNCH_PINS_SHA256=launch_pins['sha256'])
    return env


def validate_task_environment(reference,profile_ref,launch_pins=None):
    environment=read(reference)
    for kind,ref in (('PROFILE',profile_ref),('LAUNCH_PINS',launch_pins)):
        name='DM_UNLOADED_'+kind
        if ref is None:
            if name in environment or name+'_SHA256' in environment:
                raise ValueError('Unexpected premature launch binding in task environment')
        elif environment.get(name)!=ref['path'] or environment.get(name+'_SHA256')!=ref['sha256']:
            raise ValueError('Task environment belongs to another '+kind+' binding')
    if (environment.get('ROS_DOMAIN_ID')!='0' or environment.get('ROS_LOCALHOST_ONLY')!='0'
            or environment.get('LD_PRELOAD')):
        raise ValueError('Task environment requires physical domain0/local0 without preload')
    return environment


def retained_parser_evidence(*,profile_ref,original_preflight,checker,output,environment):
    """Record this plan's actual retained-parser run, without rebuilding it."""
    profile=read(profile_ref);original=read(original_preflight)
    if profile['profile_id'] in BOUNDED_PROGRAMS:
        bundle=read(profile['source_bundle'])
        if bundle['source_binary']['sha256'] != BOUNDED_PROGRAMS[profile['profile_id']]:
            raise ValueError('Unselected source parser bundle')
        original=dict(original,**{k:bundle[k] for k in ('source_binary','source_cpp','plan_header','build')})
    run_ref=reference(Path(profile_ref['path']).with_name('PARSER-RUN.json'));run=read(run_ref)
    for key in ('source_binary','source_cpp','plan_header','validator','parser_binary','build'):
        checked(original[key])
    checked(checker)
    if checker['sha256']!=original['checker']['sha256']:
        raise ValueError('Retained source parser checker changed')
    if (original['parser_binary']['sha256']!='a55546a881c45ef3f705c559f4f671831c9e69ab611f67b24c756bf34b24e471'
            or run['command']!=[original['parser_binary']['path'],profile['plan']['path']]
            or run['returncode']!=0
            or json.loads(run['stdout'])!=dict(passed=True,rows=13001,duration=26,axis=3)):
        raise ValueError('Actual current-plan retained parser evidence differs')
    build=subprocess.run([original['source_binary']['path'],'--build-info'],capture_output=True,text=True,timeout=5,env=environment)
    build_run=put(Path(output).with_suffix('.build-info.json'),dict(returncode=build.returncode,
        stdout=build.stdout,stderr=build.stderr,source_started=False))
    if build.returncode:raise ValueError('Selected producer build-info failed: '+build.stderr)
    info=json.loads(build.stdout)
    if (build.returncode or info['source_sha256']!=original['source_cpp']['sha256']
            or info['plan_header_sha256']!=original['plan_header']['sha256']):
        raise ValueError('Selected producer parser/build identity changed')
    return put(output,dict(passed=True,rows=13001,duration=26,axis=3,hardware_admission=False,
        source_started=False,plan=profile['plan'],checker=checker,current_run=run_ref,
        retained_parser_qualification=original_preflight,source_build_info=info,build_info_run=build_run,
        **{k:original[k]for k in('source_binary','source_cpp','plan_header','validator','parser_binary','build')}))
