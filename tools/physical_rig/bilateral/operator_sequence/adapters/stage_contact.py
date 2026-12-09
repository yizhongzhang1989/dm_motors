"""Prepare one selected contact case; original owner and guards execute it."""
from pathlib import Path
import argparse, json, subprocess, sys, time
from workflow_common import admission, ref, read, checked, put, module, ordinal, startup_environment, WORKSPACE, HERE


def binding_identifiers(c, contract_reference):
    """Stable per-contract identifiers, checked by the selected original API."""
    from bind_unloaded_active import validate_identifiers
    session = 'workflow_'+c['active_trial']+'_'+contract_reference['sha256'][:16]
    c_source = session+'_C'
    validate_identifiers(session,c_source)
    return dict(session=session,c_source=c_source)


def bind_sequence_timing(task_ref,policy_reference):
    """Bind the already-qualified observer with CPU15 reserved at original50s."""
    if policy_reference!=ref(HERE.parent/'TIMING-POLICY.json'):
        raise ValueError('Exact sequence timing policy required')
    policy=read(policy_reference);q=read(policy['qualification']);checked(policy['observer'])
    if (q.get('passed')is not True or q['observer']!=policy['observer']or q['reserved_cpus']!=[15]
            or q['maximum_seconds']<50. or policy['duration_s']!=50. or policy['reserved_cpus']!=[15]
            or policy['ordinary_owner_cpus']!='0-15' or policy['parent_cpu']!=15 or policy['parent_priority']!=1):
        raise ValueError('Original parent timing and qualified reserved-CPU observer required')
    c=read(task_ref);core=read(c['current_binding']);root=Path(c['task_directory'])
    if c['role']!='active':raise ValueError('Only active task uses timing observer')
    roles={'broker':core['broker_record']['identity']}
    roles.update({name:next(row['identity']for row in core['selected_driver_records']if '__ns:=/motor_'+str(a)in row['identity']['args'])for a,name in enumerate('ABC',1)})
    config=put(root/'THREAD-TIMING-CONFIG.json',dict(duration_s=50.,reserved_cpus=[15],
        processes={k:{j:v[j]for j in('pid','start_ticks')}for k,v in roles.items()}))
    return put(root/'THREAD-TIMING-BINDING.json',dict(config=config,observer=policy['observer'],
        qualification=policy['qualification'],current_binding=c['current_binding'],runtime_profile=c['runtime_profile'],sequence_policy=policy_reference))


def stage(contract_reference, which):
    c, family, directory = admission(contract_reference)
    identifiers = binding_identifiers(c,contract_reference)
    trial = directory/c['active_trial']
    runtime = Path(c['runtime_build']['path']).parent/'active'
    tooling = Path(c['selected_tooling'])
    sys.path.insert(0,str(WORKSPACE.parent))
    from prepare_unloaded_profile import prepare
    import prepare_unloaded_lifecycle as lifecycle
    import prepare_unloaded_task as task
    from run_unloaded_lifecycle import observe

    def fresh(wrapper):
        return module('case_actual_core',checked(wrapper)).fresh()

    def make_lifecycle(purpose, profile, wrapper, binding, snapshot):
        base = c['initial_environment'] if purpose == 'startup' else startup_environment(trial, profile, binding)
        prepared = lifecycle.prepare(output=trial/purpose,purpose=purpose,profile_ref=profile,
            task_plan=ref(trial/'profile/RESTORATION-TASK.json'),execution_contract=contract_reference,
            lifecycle_bundle=c['lifecycle_bundle'],runtime=runtime,workspace=WORKSPACE,
            current_wrapper=wrapper,current_binding=binding,fresh=snapshot,base_environment=read(base),
            binding_template=ref(WORKSPACE/'session1591-runtime-binding001/lifecycle-passive-restoration-fixture003/transition/BINDINGS.json'),
            hardware_admission=True)
        result = put(trial/purpose/'PREPARATION.json',prepared)
        run = subprocess.run(['/usr/bin/python3','-B',str(tooling/'preflight_unloaded_lifecycle.py'),result['path']],
            env=read(prepared['environment']),capture_output=True,text=True,timeout=45)
        put(trial/purpose/'PRECHECK-RUN.json',dict(returncode=run.returncode,stdout=run.stdout,stderr=run.stderr))
        if run.returncode:
            raise RuntimeError('Actual lifecycle preflight rejected '+purpose+': '+run.stderr)
        return result

    if which == 'profile':
        entry = read(directory/'ACTIVE-ENTRY-CORE.json')
        if not entry['passed'] or not entry['normal_restoration_complete']:
            raise ValueError('Fresh stopped static entry required')
        for key in ('current_wrapper','current_binding','static_entry'):
            checked(entry[key])
        if entry['current_binding'] != c['initial_binding'] or entry['current_wrapper'] != c['initial_wrapper']:
            raise ValueError('Static entry is not this case initial core')
        trial.mkdir()
        sys.path.insert(0,str(runtime/'supervisor'))
        old = read(family['actual_profile'])
        source = module('case_source',runtime/'supervisor'/Path(old['source_profile']['path']).name)
        geometry_path = runtime/'supervisor'/Path(old['source_geometry']['path']).name
        geometry = source if geometry_path == Path(source.__file__) else module('case_geometry',geometry_path)
        if ref(source.__file__)['sha256'] != old['source_profile']['sha256'] or ref(geometry.__file__)['sha256'] != old['source_geometry']['sha256']:
            raise ValueError('Complete-cycle source/geometry bytes changed')
        from coherent_entry_snapshot import acquire
        from unloaded_task_context import verify_loaded_entry
        provenance = dict(software_fixture=False,execution_contract=contract_reference,
            entry_policy=('direct_held_static_entry_v1' if c['family']=='direct_held' else 'positive_complete_static_entry_v1' if c['family']=='positive' else 'negative_normalized_complete_static_entry_v1'),
            static_entry=entry['static_entry'],operating_parameters=c['operating_parameters'])
        entry_profile = dict(profile_id=family['profile_id'],role='active',provenance=provenance)
        snapshot = acquire(lambda:fresh(entry['current_wrapper']),lambda v:verify_loaded_entry(v,entry_profile),trial/'PROFILE-ENTRY-ACQUISITION')
        fr = put(trial/'INITIAL-FRESH.json',snapshot)
        provenance['fresh'] = fr
        states = snapshot['snapshot']
        args = dict(output=trial/'profile',role='active',task_id=c['active_trial'],
            positions={a:states[p]['state']['position'] for a,p in [(1,'8081'),(2,'8082'),(3,'8088')]},
            native_C=states['8088']['state']['native_position'],parameter_reference=c['active_parameters'],
            installation=read(c['installation']),provenance=provenance,sources=(source,geometry))
        if c['family']=='negative':
            args['native_A']=states['8081']['state']['native_position']
        profile = prepare(**args)
        put(trial/'PARAMETERS.json',read(c['active_parameters']))
        return make_lifecycle('startup',profile,entry['current_wrapper'],entry['current_binding'],fr)

    profile = ref(trial/'profile/PROFILE.json')
    cfg = read(trial/'startup/LIFECYCLE-CONFIG.json')
    wrapper = ref(cfg['paths']['wrapper'])
    binding = ref(trial/'startup/completed/COMPLETED.json')
    envref = startup_environment(trial,profile,binding)
    if which == 'entry':
        prepared = task.prepare_entry(output=trial/'entry',profile_ref=profile,current_wrapper=wrapper,
            current_binding=binding,execution_contract=contract_reference,owner_bundle=c['owner_bundle'],
            runtime_build=c['runtime_build'],base_environment=envref,workspace=WORKSPACE,hardware_admission=True)
        value = read(prepared)
        result = observe(value['command'],read(value['environment']),trial/'entry','entry-owner',value['maximum_elapsed_seconds'])
        put(trial/'entry/OWNER-RUN.json',result)
        if result['returncode']:
            raise RuntimeError('Actual paired entry failed')
        fr = put(trial/'BEFORE-IDLE-FRESH.json',fresh(wrapper))
        make_lifecycle('restoration',profile,wrapper,binding,fr)
        pins = read(ref(WORKSPACE/'session1587-physical-task001/supervisor/PHYSICAL-PINS.json'))
        # Retain task format; bind all core executable identities to actual startup.
        core = read(binding)
        records = {'broker':core['broker_record']['identity'],'legacy':core['core'][-1]}
        for axis,name in enumerate('ABC',1):
            records[name]=next(r['identity'] for r in core['selected_driver_records'] if '__ns:=/motor_'+str(axis) in r['identity']['args'])
        for name,i in records.items():
            pins[name]=dict(path=i['program'],sha256=i['program_sha256'])
        pins['B_preload']=ref(read(core['core_environments'][str(records['B']['pid'])])['LD_PRELOAD'])
        p=read(profile)
        pins['producer']=family['producer']
        pins['controller']=p['controller']
        pins['recovery']=ref(trial/'restoration/transition/EXECUTION-CHECKS001.json')
        for value in pins.values():checked(value)
        pinsref=put(trial/'LAUNCH-PINS.json',pins)
        base=task.prepare_base(task=trial/'task',output=trial/'capture',profile_ref=profile,
            current_wrapper=wrapper,current_binding=binding,execution_contract=contract_reference,
            owner_bundle=c['owner_bundle'],runtime_build=c['runtime_build'],base_environment=envref,
            entry_reference=ref(trial/'entry/capture/ENTRY.json'),workspace=WORKSPACE,
            trial_id=c['active_trial'],launch_pins=pinsref,hardware_admission=True)
        bind_sequence_timing(read(base)['configuration'],c['thread_timing_policy'])
        sys.path.insert(0,str(Path(c['evaluator_build']['path']).parent))
        from prepare_loaded_evaluation import register_epoch
        prepare_scoring=module('case_scoring_preparer',checked(family['scoring_preparer'])).prepare
        epoch=register_epoch(workspace=WORKSPACE,current_binding=binding,fresh=fr,
            reference_ref=family['registered_reference'],output=trial/'REGISTERED-EPOCH.json')
        scoring=prepare_scoring(output=trial,task_directory=trial/'task',capture_directory=trial/'capture',
            workspace=WORKSPACE,profile_ref=profile,runtime_build=c['runtime_build'],evaluator_build=c['evaluator_build'],
            current_binding=binding,entry_fresh=fr,registered_epoch=epoch)
        return put(trial/'SCORING-PREPARATION.json',scoring)

    if which != 'binding':raise ValueError('Unknown preparation stage')
    import complete_unloaded_binding as complete
    import bind_unloaded_active as active
    base=read(trial/'task/BASE-PREPARATION.json')
    configuration=base['configuration']
    observations=complete.normalize_active(configuration)
    active.bind(task=trial/'task',runtime=runtime,profile_ref=profile,launch_pins_ref=ref(trial/'LAUNCH-PINS.json'),
        templates={k:ref(WORKSPACE/'session1587-physical-task001'/(name+'-CONFIG.json')) for k,name in [('parent','PARENT'),('monitor','MONITOR')]},
        observations=observations,source_environment=base['environment'],
        **identifiers)
    from selected_entry_validation import command
    result=subprocess.run(command(configuration),env=read(base['environment']),capture_output=True,text=True,timeout=45)
    put(trial/'task/FINAL-VALIDATION-RUN.json',dict(returncode=result.returncode,stdout=result.stdout,stderr=result.stderr))
    if result.returncode:raise RuntimeError('Actual complete entry rejected: '+result.stderr)
    scoring=read(trial/'SCORING-PREPARATION.json')
    sys.path.insert(0,str(Path(c['evaluator_build']['path']).parent))
    validator=module('case_scoring_binding',checked(family['scoring_binding']))
    proof=validator.validate_prepared(scoring,evaluator_build=c['evaluator_build'],runtime_build=c['runtime_build'])
    proof.update(current_controller=c['controller'],evaluation=scoring['evaluation'],admission_inputs=scoring['admission_inputs'])
    proofref=put(trial/'SCORING-BINDING-REVIEW.json',proof)
    ingress=[ref(trial/'entry/OWNER-RUN.json'),read(profile)['provenance']['static_entry'],
        *scoring['admission_inputs'],proofref,c['family_packages'],c['sequence_requests'],c['active_parameters'],c['operating_parameters']]
    return task.finalize(task_ref=configuration,recovery_preparation=ref(trial/'restoration/PREPARATION.json'),
        recovery_checks=ref(trial/'restoration/transition/EXECUTION-CHECKS001.json'),physical_invocation=ordinal(c),
        validation=ref(trial/'task/FINAL-ENTRY-VALIDATION.json'),ingress_files=ingress)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--contract',required=True);p.add_argument('--sha256',required=True)
    p.add_argument('stage',choices=['profile','entry','binding']);a=p.parse_args()
    print(json.dumps(stage(dict(path=a.contract,sha256=a.sha256),a.stage)))
