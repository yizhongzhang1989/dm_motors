"""Finite retained B group, with original static reference, STOP and audit at each step."""
from pathlib import Path
import argparse,ast,json,sys,time,traceback
Q=Path(__file__).resolve().parent;W=Q.parent
sys.path.insert(0,str(Q/'adapters'))
from workflow_common import ref,read,put,checked,module,STATUS
from positioning_route import predict,negative_chain,positive_chain,checkpoint
from sequence_budget import reserve
from operator_cancellation import require_running

PROGRAMS=['positioning_dispatch.py','positioning_segment.py','positioning_static.py','positioning_static_prefix.py',
          'positioning_route.py','positioning_group.py','sequence_budget.py','initial_positioning.py']


def profile_id(entry):
    component=read(entry['source_component'])
    if 'profile_id'in component:return component['profile_id']
    path=Path(entry['bindings'])/'b_positioning_profile.py'
    tree=ast.parse(path.read_text())
    return next(ast.literal_eval(n.value)for n in tree.body if isinstance(n,ast.Assign)and any(isinstance(t,ast.Name)and t.id=='PROFILE_ID'for t in n.targets))


def stage_contract(sequence_reference,key,trial,ordinal,directory,state,reservation,static_path):
    sequence=read(sequence_reference);entry=read(Q/'POSITIONING-PACKAGES-v2.json')['entries'][key]
    root=Path(sequence_reference['path']).parent
    return dict(sequence_plan=sequence_reference,resource_reservation=reservation,positioning_key=key,
        positioning_packages=ref(Q/'POSITIONING-PACKAGES-v2.json'),positioning_build=entry['build'],
        phase_directory=str(root),segment_directory=str(directory),static_directory=str(directory),
        static_entry_path=str(static_path),B_trial=trial,reserved_B_trial=trial,B_physical_invocation=ordinal,
        current_binding=state['current_binding'],current_wrapper=state['current_wrapper'],
        current_environment=state['current_environment'],current_preparation=state['current_preparation'],
        phase_start=sequence['phase_start'],phase_deadline=sequence['phase_deadline'],preparation_deadline=sequence['preparation_deadline'],
        closed_marker=str(root/'CLOSED.json'),hardware_admission=True,software_fixture=False,
        maximum_physical_calls=1,maximum_B_calls=1,maximum_AB_calls=entry['legacy_static_AB_allowance'],actual_maximum_AB_calls=0,
        maximum_AC_calls=0,maximum_controller_startups=0,maximum_core_transition_calls=1,
        maximum_static_readers=1,maximum_paired32_readers=1,automatic_retry=False,
        entry_policy='direct_held_static_entry_v1',admission_scope='direct_held_release_only',
        static_package=ref(Q/('POSITIVE-POSITIONING-STATIC-PACKAGE.json' if key.startswith('positive_') else 'POSITIONING-STATIC-PACKAGE.json')),
        root_prefix_worker=ref(W/'session1886-current-long-release-validation001/B-root-prefix.py'),
        source_refs=[ref(Q/name)for name in PROGRAMS]+[ref(Q/'POSITIONING-PACKAGES-v2.json'),ref(Q/'POSITIONING-STATIC-PACKAGE.json'),ref(Q/'POSITIVE-POSITIONING-STATIC-PACKAGE.json')])


def execute(sequence_reference,group,directory,first_trial,*,prior_checkpoint=None,original_static=None,original_static_contract=None):
    sequence=read(sequence_reference);root=Path(sequence_reference['path']).parent;directory=Path(directory)
    if (sequence['positioning_driver']!=ref(__file__) or sequence.get('hardware_admission')is not True
            or sequence.get('software_fixture')is not False or directory.parent!=root/'positioning'
            or directory.exists() or (root/'SEQUENCE-FAILURE.json').exists() or (root/'CLOSED.json').exists()
            or time.monotonic()+600>=sequence['phase_deadline'] or time.monotonic()>=sequence['preparation_deadline']):
        raise ValueError('Exact new declared positioning group required')
    state=read(STATUS)
    if (state['active_phase']!=str(root) or not state['work_in_progress'] or not state['normal_restoration_complete']
            or not state['all_axes_disabled']):raise ValueError('Stopped current sequence required')
    if not isinstance(first_trial,int)or first_trial<807:raise ValueError('Next prospective B identity required')
    require_running(root)
    directory.mkdir(parents=True)
    intent=put(directory/'OWNER-INTENT.json',dict(at=time.monotonic(),source=ref(__file__),group=group,sequence=sequence_reference,
        first_trial=first_trial,automatic_retry=False))
    def child(program,contract,environment,label):
        require_running(root)
        sys.path.insert(0,str(W/'session1771-preparation-receipt-runtime001/tooling'))
        from run_unloaded_lifecycle import observe
        args=program.split(':');command=['/usr/bin/python3','-B',str(Q/args[0]),*args[1:],
            '--contract',contract['path'],'--sha256',contract['sha256']]
        value=observe(command,read(environment),directory,label,250.)
        receipt=put(directory/(label.upper()+'-RUN.json'),value)
        if value['returncode']:raise RuntimeError('Positioning child failed: '+receipt['path'])
        return receipt
    try:
        observer=module('group_current_core',checked(state['current_wrapper']))
        if observer.D!=read(state['current_binding']):raise ValueError('Group current core mismatch')
        fresh=observer.fresh();put(directory/'ENTRY-FRESH.json',fresh)
        if group=='initial_positive_continuation':
            from initial_positioning import admit
            put(directory/'INITIAL-CONTINUATION-REVIEW.json',admit(sequence['initial_resume_policy'],state,fresh))
        if group=='initial_positive_ready':
            from initial_positioning import ready
            proof=put(directory/'INITIAL-READY-REVIEW.json',ready(sequence['initial_resume_policy'],state,fresh))
            return put(directory/'GROUP-CLOSED.json',dict(passed=True,at=time.monotonic(),sequence=sequence_reference,
                intent=intent,initial_ready=proof,reviews=[],static_entry=None,static_reference_contract=None,
                next_B_trial=first_trial,physical_calls=0,normal_restoration_complete=True,automatic_retry=False))
        b=fresh['snapshot']['8082']['state'];prediction=predict(group,b['position'],b['native_position'])
        put(directory/'PREDICTION.json',prediction)
        category='cross_surface'if group.startswith('cross_')else 'initial_positive_egress'if group=='initial_positive_continuation'else group
        first='B'+str(first_trial);first_reservation=reserve(sequence_reference,'B',first,category)
        use_chain=group not in ('positive_reentries','initial_positive_continuation','positive_loaded_egress','positive_mid_outward200','held_outward24')
        static_reference=original_static;static_contract=original_static_contract
        if group=='cross_near':
            if not all((prior_checkpoint,original_static,original_static_contract)):raise ValueError('Original cross-prefix checkpoint required')
            put(directory/'CHECKPOINT-REVIEW.json',checkpoint(prior_checkpoint,original_static,state['current_binding']))
        elif use_chain:
            if any((prior_checkpoint,original_static,original_static_contract)):raise ValueError('No replacement static reference admitted')
            c=stage_contract(sequence_reference,prediction['steps'][0]['key'],first,state['physical_parent_invocations']+1,
                directory,state,first_reservation,directory/'STATIC-ENTRY.json')
            c.update(admission_scope='static_reference_qualification_only',maximum_B_calls=0,maximum_AB_calls=0,
                maximum_physical_calls=0,maximum_core_transition_calls=0)
            static_contract=put(directory/'STATIC-REFERENCE-CONTRACT.json',c)
            child('positioning_static.py',static_contract,state['current_environment'],'static')
            static_reference=ref(directory/'STATIC-ENTRY.json')
        chain_ref=None
        if use_chain:
            if group=='initial_positive_egress':
                entries=read(Q/'POSITIONING-PACKAGES-v2.json')['entries'];stages=[]
                for i,step in enumerate(prediction['steps']):
                    entry=entries[step['key']];component=read(entry['source_component']);trial='B'+str(first_trial+i)
                    stages.append(dict(kind=step['key'],key=step['key'],trial=trial,
                        physical_invocation=state['physical_parent_invocations']+1+i,profile_id=profile_id(entry),
                        source_component=entry['source_component'],build=entry['build'],
                        review_path=str(directory/trial/'independent-audit/REVIEW.json'),auditor=ref(Path(entry['bindings'])/'audit_b_positioning.py')))
                chain=dict(schema=1,kind='positive_short_long_v1',stages=stages,maximum_B_calls=2,
                    static_entry=static_reference,static_reference_contract=static_contract,initial_binding=state['current_binding'],
                    phase_deadline=sequence['phase_deadline'],preparation_deadline=sequence['preparation_deadline'],
                    closed_marker=str(root/'CLOSED.json'),automatic_retry=False,hardware_admission=False)
            else:
                chain_builder=positive_chain if group in ('positive_return','held_inward24','positive_bridge_only') else negative_chain
                chain=chain_builder(prediction,static_entry=static_reference,static_contract=static_contract,
                    current_binding=state['current_binding'],first_trial=first_trial,first_ordinal=state['physical_parent_invocations']+1,
                    directory=directory,phase_deadline=sequence['phase_deadline'],preparation_deadline=sequence['preparation_deadline'],
                    closed_marker=root/'CLOSED.json')
            chain_ref=put(directory/'ROUTE-CHAIN.json',chain)
        reviews=[]
        for i,step in enumerate(prediction['steps']):
            require_running(root)
            state=read(STATUS);trial='B'+str(first_trial+i);stage=directory/trial;stage.mkdir()
            reservation=first_reservation if i==0 else reserve(sequence_reference,'B',trial,category)
            c=stage_contract(sequence_reference,step['key'],trial,state['physical_parent_invocations']+1,stage,state,
                reservation,static_reference['path']if use_chain else stage/'STATIC-ENTRY.json')
            if group=='initial_positive_continuation':
                c['initial_resume_policy']=sequence['initial_resume_policy']
                c['source_refs'].append(sequence['initial_resume_policy'])
            if use_chain:
                if c['B_physical_invocation']!=chain['stages'][i]['physical_invocation']:raise ValueError('No interleaved physical operation allowed')
                c.update(positioning_chain=chain_ref,positioning_stage=i,static_reference_contract=static_contract)
                if reviews:c['predecessor_review']=reviews[-1]
            contract=put(stage/'EXECUTION-CONTRACT.json',c)
            if not use_chain:child('positioning_static.py',contract,state['current_environment'],trial+'-static')
            for action in ('prepare','prefix','run'):
                child('positioning_segment.py:'+action,contract,state['current_environment'],trial+'-'+action)
            review=ref(stage/'independent-audit/REVIEW.json')
            if not read(review)['passed']:raise ValueError('Positioning audit failed')
            reviews.append(review)
        return put(directory/'GROUP-CLOSED.json',dict(passed=True,at=time.monotonic(),sequence=sequence_reference,intent=intent,
            reviews=reviews,static_entry=static_reference,static_reference_contract=static_contract,
            next_B_trial=first_trial+len(reviews),physical_calls=len(reviews),normal_restoration_complete=True,automatic_retry=False))
    except BaseException as error:
        failure=put(directory/'FAILURE.json',dict(at=time.monotonic(),error=repr(error),traceback=traceback.format_exc(),
            automatic_retry=False,next_operation_admitted=False,normal_restoration_complete=read(STATUS).get('normal_restoration_complete')))
        if not(root/'SEQUENCE-FAILURE.json').exists():put(root/'SEQUENCE-FAILURE.json',dict(positioning_failure=failure))
        raise
