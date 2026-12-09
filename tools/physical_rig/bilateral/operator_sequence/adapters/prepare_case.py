"""Bind a sequence request only after its actual positioning is complete."""
from pathlib import Path
import argparse,json,time
from workflow_common import ref,read,put,checked,HERE,PACKAGES,REQUESTS,STATUS,WORKSPACE


def construct(sequence_reference,index,directory,state,*,software_fixture=False):
    sequence=read(sequence_reference)
    if (sequence.get('software_fixture') is not software_fixture
            or sequence.get('hardware_admission') is not (not software_fixture)
            or sequence['sequence_requests'] != ref(REQUESTS) or sequence['family_packages'] != ref(PACKAGES)):
        raise ValueError('Exact prospective sequence and fixture scope required')
    case=next(row for row in read(ref(REQUESTS))['requests'] if row['index']==index)
    family=read(ref(PACKAGES))['families'][case['family']]
    directory=Path(directory).resolve()
    if not software_fixture:
        if (state['active_phase'] != str(Path(sequence_reference['path']).parent)
                or not state['work_in_progress'] or not state['normal_restoration_complete']
                or not state['all_axes_disabled'] or not state['current_ordinary_core_restored']
                or state['current_work_sequence_case'] != index):
            raise ValueError('Current stopped ordinary state and selected case required')
        for earlier in range(1,index):
            prior=read(directory.parent/('case%02d'%earlier)/'CASE-CLOSED.json')
            if prior.get('passed') is not True:raise ValueError('Previous case failed or incomplete')
        if time.monotonic()+600>=sequence['phase_deadline']:
            raise ValueError('Original sequence cleanup reserve exhausted')
    template=read(Path(family['actual_successful_template']).parent/'EXECUTION-CONTRACT.json')
    c=dict(family_packages=ref(PACKAGES),sequence_requests=ref(REQUESTS),sequence_plan=sequence_reference,
        case_directory=str(directory),case_index=index,family=case['family'],active_trial=case['trial'],
        active_physical_invocation=state['physical_parent_invocations']+1,
        prior_physical_invocations=state['physical_parent_invocations'],
        active_parameters=case['parameters'],parameters=case['parameters'],operating_parameters=case['operating_parameters'],
        selected_tooling=family['tooling'],initial_binding=state['current_binding'],
        initial_wrapper=state['current_wrapper'],initial_environment=state['current_environment'],
        initial_preparation=state['current_preparation'],
        hardware_admission=not software_fixture,software_fixture=software_fixture,automatic_retry=False,
        phase_start=sequence['phase_start'],phase_deadline=sequence['phase_deadline'],
        preparation_deadline=sequence['preparation_deadline'],closed_marker=str(directory/'CLOSED.json'),
        maximum_physical_calls=1,maximum_AB_calls=1,maximum_B_calls=0,maximum_AC_calls=0,
        maximum_controller_startups=1,maximum_core_transition_calls=2,maximum_static_readers=1,
        maximum_paired32_readers=2,release_observation_s=5,held_12s_qualification_transferred=False,
        taskset_program=ref('/usr/bin/taskset'),ordinary_owner_cpus='0-15',thread_timing_policy=ref(HERE.parent/'TIMING-POLICY.json'),
        source_refs=[ref(p) for p in sorted(HERE.glob('*.py'))]+[ref(PACKAGES),ref(REQUESTS)],
        matrix_credit=0,lightness_pair_credit=0,damping_comparison_credit=0,
        counter_scope='Work-sequence attempt; preserve old same_issue_physical_attempts and all qualified ledgers.')
    for key,selected in [('runtime_build','selected_runtime'),('owner_bundle','selected_owner'),
            ('lifecycle_bundle','selected_lifecycle'),('evaluator_build','selected_evaluation'),
            ('installation','installation'),('controller','controller'),('controller_replay','controller_replay')]:c[key]=family[selected]
    for key in ['entry_policy','admission_scope']:
        c[key]=template[key]
    for key,selected in [('static_owner_bundle','selected_owner'),('static_runtime_build','selected_runtime')]:
        c[key]=family[selected] if case['family']=='direct_held' else template[key]
    c['static_profile_preparer']=template.get('static_profile_preparer',ref(WORKSPACE/'session1771-preparation-receipt-runtime001/tooling/static_entry_profile.py'))
    c['static_prefix_worker']=ref(Path(family['actual_successful_template']).parent/'static_prefix_worker.py')
    if case['family']=='negative':c['negative_aggregate']=template['negative_aggregate']
    else:c['positive_aggregate']=ref(WORKSPACE/'session1653-bounded-K200-repeat-batch001/review_member.py')
    if case['family']=='direct_held':
        c['static_profile_preparer']=ref(Path(family['tooling'])/'static_entry_profile.py')
        c['held_aggregate']=ref(HERE/'held_case_assessment.py')
        c['held_runtime_requirements']=ref(HERE.parent/'HELD-RUNTIME-REQUIREMENTS.json')
        c['source_refs'] += [c['held_aggregate'],c['held_runtime_requirements']]
    c.update(functional_release_requirement=ref(HERE.parent/'FUNCTIONAL-RELEASE-REQUIREMENT.json'),functional_release_classifier=ref(HERE.parent/'release_classification.py'),functional_aggregate=ref(HERE.parent/'functional_aggregate.py'),original_scores_preserved=True)
    c.update(functional_held_requirement=ref(HERE.parent/'FUNCTIONAL-HELD-REQUIREMENT.json'),functional_held_classifier=read(HERE.parent/'FUNCTIONAL-HELD-REQUIREMENT.json')['classifier'])
    c['source_refs'] += [c[k]for k in ['functional_release_requirement','functional_release_classifier','functional_aggregate','functional_held_requirement','functional_held_classifier']]
    c['source_refs'] += [c[k] for k in ['static_profile_preparer','static_prefix_worker','taskset_program','thread_timing_policy']]
    return c


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--sequence',required=True);p.add_argument('--sha256',required=True)
    p.add_argument('--index',required=True,type=int);p.add_argument('--directory',required=True,type=Path);a=p.parse_args()
    state=read(STATUS);c=construct(dict(path=a.sequence,sha256=a.sha256),a.index,a.directory,state)
    a.directory.mkdir();put(a.directory/'ENTRY-STATUS.json',state)
    print(json.dumps(put(a.directory/'EXECUTION-CONTRACT.json',c)))
