"""Bind retained direct-loaded scoring and independently observed startup epoch.

File operations only. Neither function reads the live rig or sends a command.
The caller supplies the current qualified startup and its fresh disabled state.
"""
import gzip
import importlib.util
import json
from pathlib import Path
import struct
import time

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from unloaded_runtime_context import read,checked,profile_scope,HELD_PROFILE_ID


def register_epoch(*,workspace,current_binding,fresh,reference_ref,output,historical=False):
    workspace=Path(workspace);binding=read(current_binding);snapshot=read(fresh)
    transition=binding['transition'];result=read(transition)
    raw=reference(Path(transition['path']).with_name('wire.jsonl.gz'))
    completion=result['completion_wire'];checked(completion)
    checker=workspace/'session1589ab-positive-direct-loaded-cycle001/selected_epoch.py'
    if reference(checker)['sha256']!='28e67de21b3fc3a20d47b61a2e3d052e1600390efe6466f07bbe46cb014b2612':
        raise ValueError('Retained selected-epoch decoder changed')
    spec=importlib.util.spec_from_file_location('retained_loaded_epoch',checker)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    with gzip.open(raw['path'],'rt')as stream:rows=[json.loads(line)for line in stream]
    with gzip.open(completion['path'],'rt')as stream:completions=[json.loads(line)for line in stream]
    audit=module.decode(result,binding,rows,snapshot,completions)
    if not result['success']or result['recovered']or audit['selected_final_stage']!='candidate':
        raise ValueError('Normal selected startup required for contact registration')
    if snapshot['checked_at']<result['finished']:raise ValueError('Disabled state precedes completed startup')
    rx,first=audit['raw_register_rx'],audit['first_native'];data=bytes.fromhex(first['data'])
    value=struct.unpack('<f',bytes.fromhex(rx['data'])[4:])[0]
    independent=read(reference_ref)['reference']
    if abs(audit['offset']-independent['native_to_absolute_offset'])>=65536*(25/65535)/2:
        raise ValueError('Independent region and actual epoch differ in absolute turn')
    audit.update(current_binding=current_binding,current_transition=transition,source=raw,checker=reference(checker))
    return put(output,dict(at=time.monotonic(),passed=True,before_any_physical_GO=not historical,
        historical_derivation=historical,epoch=dict(axis=2,pmax=12.5,register80=value,
        register80_rx=rx['ns']*1e-9,native_anchor_rx=first['ns']*1e-9,
        native_anchor_code=(data[1]<<8)|data[2],native_anchor_status=data[0]>>4,
        native_anchor_velocity=((data[3]<<4)|(data[4]>>4))*100/4095-50,source=raw),
        raw_register_tx=audit['raw_register_tx'],raw_register_rx=rx,raw_first_native=first,
        current_offset=audit['offset'],current_absolute_to_native_verified=True,current_fresh=fresh,
        reference=reference_ref,current_binding=current_binding,contact_not_assumed=True,
        chronology_audit=audit,actual_completion_wire=completion,hardware_admission=False))


def require_current_epoch(epoch,current_binding,reference_ref):
    if (epoch.get('passed')is not True or epoch.get('before_any_physical_GO')is not True
            or epoch.get('historical_derivation')or epoch.get('synthetic_fixture_only')or epoch.get('software_fixture')
            or epoch['current_binding']!=current_binding or epoch['reference']!=reference_ref):
        raise ValueError('Actual current pre-GO registered epoch required')
    core=read(current_binding)
    audit=epoch['chronology_audit']
    if (audit['current_binding']!=current_binding or audit['current_transition']!=core['transition']
            or audit['source']!=epoch['epoch']['source']or audit['epoch']!=core['epoch']
            or audit['offset']!=epoch['current_offset']):
        raise ValueError('Current core and original startup chronology differ')
    for item in (epoch['epoch']['source'],epoch['actual_completion_wire'],epoch['current_fresh'],audit['checker']):checked(item)


def prepare(*,output,task_directory,capture_directory,workspace,profile_ref,runtime_build,
            evaluator_build,current_binding,entry_fresh,registered_epoch,software_fixture=False):
    output=Path(output);workspace=Path(workspace);task=Path(task_directory)
    p=read(profile_ref);profile_scope(p);build=read(evaluator_build);read(runtime_build)
    if p['profile_id']!=HELD_PROFILE_ID or p['role']!='active':raise ValueError('Fixed direct-loaded profile required')
    if (task/'PHYSICAL-INTENT.json').exists():raise ValueError('Scoring must be bound before any task motion')
    if type(software_fixture)is not bool:raise ValueError('Explicit fixture scope required')
    for item in build['files']:checked(item)
    old=workspace/'session1589ab-positive-direct-loaded-cycle001'
    template=reference(old/'AB772/MEASUREMENT-PLAN001.json');m=read(template)
    epoch=read(registered_epoch);checked(current_binding);checked(entry_fresh)
    if not software_fixture:
        if p.get('provenance',{}).get('software_fixture'):raise ValueError('Synthetic profile cannot prepare physical scoring')
        require_current_epoch(epoch,current_binding,m['registered_native_reference'])
        core=read(current_binding)
        if core['C_plan']!=p['plan']:raise ValueError('Actual core uses another source plan')
    elif not p.get('provenance',{}).get('software_fixture'):
        raise ValueError('Software scoring requires an explicitly synthetic profile')
    helper=Path(evaluator_build['path']).parent/'helpers'
    parameters=read(p['parameter_reference'])
    alignment=build.get('native_alignment')
    if alignment is not None:
        from direct_loaded_evaluation import validate_native_alignment_policy
        validate_native_alignment_policy(alignment)
        previous=m['loaded_release_contract']
        loaded=read(previous)
        loaded.update(at=time.monotonic(),base_contract=previous,
                      parameters=p['parameter_reference'],stiffness=parameters['stiffness'],
                      local_damping=parameters['local_damping'],coupling_damping=parameters['coupling_damping'],
                      native_release_alignment=alignment,historical_qualification_credit=False)
        m['loaded_release_contract']=put(output/'LOADED-RELEASE-CONTRACT.json',loaded)
        m['native_release_alignment']=alignment
    contract=put(output/'SCORING-CONTRACT.json',dict(at=time.monotonic(),
        objective='One fixed26s positive direct-loaded release; full strict hold, causal loaded tail and four complete5s recovery scores.',
        loaded_release_contract=m['loaded_release_contract'],hardware_admission=False))
    approach=read(reference(old/'NEARFACE-APPROACH-CONTRACT001.json'))
    approach.update(at=time.monotonic(),only_trial=p['task_id'],criterion=reference(helper/'nearface_approach.py'),held_window=[22.96,25.96],hardware_admission=False)
    approach_ref=put(output/'APPROACH-CONTRACT.json',approach)
    # Retain algorithm/reference data. Replace task-dependent fields, remove
    # obsolete cancelled-trial paths and explicitly inapplicable free-leg data.
    for key in ('entry_pending_actual_B','plan_is_prospective_illustration','return_end',
                'prior_prospective_measurement','performance_primary_script','held_integration_qualification_path',
                'pose_local_entry_reference','prospective_input_contract'):
        m.pop(key,None)
    m.update(at=time.monotonic(),plan=p['plan'],source_profile=p['source_profile'],profile_id=p['profile_id'],
        protocol=profile_scope(p)[0],parameter_reference=p['parameter_reference'],parameters=parameters,
        scope='One positive direct-loaded release at the explicitly selected gains; full hold and release windows.',
        stiffness=parameters['stiffness'],spring_HF_stiffness=parameters['stiffness']*parameters['spring_high_frequency_ratio'],
        entry=entry_fresh,registered_native_reference=epoch['reference'],registered_native_epoch_path=registered_epoch['path'],
        held_variableD_formula=reference(helper/'window_load_variable_d.py'),
        held_assessment=reference(helper/'held_assessment_variable_d.py'),loaded_source_history=reference(helper/'loaded_source_hold.py'),
        input_entry_geometry=read(p['model_selection'])['geometry'],template=template,software_fixture=software_fixture,
        hardware_admission=False,full_representative_credit=0)
    measurement=put(output/'MEASUREMENT-PLAN001.json',m)
    evaluation=put(output/'EVALUATION.json',dict(schema=1,at=time.monotonic(),trial=p['task_id'],workspace=str(workspace),
        task_directory=str(task.resolve()),trial_directory=str(output.resolve()),capture_directory=str(Path(capture_directory).resolve()),
        runtime_build=runtime_build,profile=profile_ref,evaluator_build=evaluator_build,measurement=measurement,
        scoring_contract=contract,registered_epoch=registered_epoch,approach_contract=approach_ref,
        software_fixture=software_fixture,hardware_admission=False))
    return dict(evaluation=evaluation,measurement=measurement,contract=contract,approach=approach_ref,
        admission_inputs=[evaluation,measurement,m['loaded_release_contract'],registered_epoch,
            evaluator_build,reference(__file__),current_binding,entry_fresh]+([alignment]if alignment is not None else []),hardware_admission=False)
