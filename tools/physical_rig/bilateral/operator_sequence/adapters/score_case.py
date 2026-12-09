"""Run the selected unchanged six complete-cycle scorers after restoration."""
from pathlib import Path
import argparse,json,subprocess,sys,time
from workflow_common import selection,read,ref,put,module,checked,WORKSPACE


def score(contract_reference):
    c,family,directory=selection(contract_reference);trial=directory/c['active_trial']
    if c['software_fixture'] or c['hardware_admission'] is not True:raise ValueError('Actual capture required')
    from run_unloaded_lifecycle import exited
    terminal=read(trial/'task/TERMINAL.json')
    if not all(exited(i) for i in terminal['owned']):raise ValueError('Capture-owned process remains live')
    result=read(trial/'ACTUAL-RESTORATION-RUN.json')
    if result['returncode']!=0 or not result['child_exit_confirmed']:raise ValueError('Restoration incomplete')
    cfg=read(trial/'restoration/LIFECYCLE-CONFIG.json');sys.path.insert(0,str(WORKSPACE.parent))
    fresh=module('final_score_core',cfg['paths']['wrapper']).fresh()
    for port in ['8081','8082','8088']:
        state=fresh['snapshot'][port]['state']
        if state['phase']!=0 or state['status']!=0 or state['active_source'] or state['target_active']:
            raise ValueError('Final source-free disabled state required')
    fresh_ref=put(trial/'FINAL-HARDWARE.json',fresh)
    put(trial/'FINAL-HARDWARE-REVIEW.json',dict(passed=True,fresh=fresh_ref,
        current_binding=ref(trial/'restoration/completed/COMPLETED.json'),current_wrapper=ref(cfg['paths']['wrapper']),
        normal_restoration=ref(trial/'ACTUAL-RESTORATION-RUN.json'),all_axes_disabled=True,source_free=True,full_usability_qualified=False))
    evaluation=ref(trial/'EVALUATION.json');build=read(c['evaluator_build']);runs=[]
    roles=(['raw','replay','held','approach','release','loaded_input'] if c['family']=='direct_held'
           else ['raw','replay','held','motion','following_release','approach'])
    for role in roles:
        program=build['evaluators'][role];checked(program)
        command=['/usr/bin/python3','-B',program['path'],'--evaluation',evaluation['path'],'--evaluation-sha256',evaluation['sha256']]
        run=subprocess.run(command,env=read(trial/'task/environment.json'),capture_output=True,text=True,timeout=120)
        receipt=put(trial/(role.upper()+'-SCORE-RUN.json'),dict(command=command,returncode=run.returncode,stdout=run.stdout,stderr=run.stderr))
        runs.append(receipt)
        if run.returncode:
            put(trial/'SCORING-RUNS.json',dict(all_exited_zero=False,runs=runs,failed_role=role))
            raise RuntimeError('Actual scorer failed: '+role)
    put(trial/'SCORING-RUNS.json',dict(all_exited_zero=True,runs=runs))
    if c['family']=='direct_held':
        assessment=checked(c['held_aggregate'])
        if assessment.resolve()!=Path(__file__).resolve().parent/'held_case_assessment.py':raise ValueError('Exact current held assessment required')
        result=module('current_held_assessment',assessment).assess(trial,c)
        if not result['passed']:raise ValueError('Prospective composed direct-held release did not pass')
        return put(trial/'WORK-SEQUENCE-PERFORMANCE.json',dict(passed=True,at=time.monotonic(),source=ref(__file__),
            contract=contract_reference,trial=c['active_trial'],family=c['family'],parameters=c['active_parameters'],
            scoring_result=result,evidence=runs,actual_controller_pairs=result['actual_controller_pairs'],
            maximum_request_error=0,normal_restoration_complete=True,original_numeric_scores_unchanged=True,
            acceptance_scope='strict_stationary_loaded_contact_with_composed_functional_release_v1',
            original_four_release_scores_passed=result['functional_release']['original_four_release_scores_passed'],
            original_strict_passed=result['original_strict_passed'],functional_definition_policy=result['functional_definition_policy'],
            complete_cycle_credit=0,representative_credit=0,lightness_pair_credit=0,damping_comparison_credit=0,
            direct_held_release_credit=1,time_temperature_aggregation_pending=True,whole_sequence_qualified=False,goal_complete=False))
    sys.path.insert(0,str(Path(c['functional_aggregate']['path']).parent))
    from functional_aggregate import assess
    result=assess(trial,c)
    put(trial/'ORIGINAL-WORK-SEQUENCE-AGGREGATE.json',dict(passed=all(result['original_checks'].values()),checks=result['original_checks'],release_checks=result['release_checks'],original_sources=result['original_sources'],original_outcome_relabelled=False))
    functional_review=put(trial/'FUNCTIONAL-RELEASE-CLASSIFICATION.json',result['functional_release'])
    held_review=put(trial/'FUNCTIONAL-HELD-CLASSIFICATION.json',result['functional_held'])
    approach_review=put(trial/'FUNCTIONAL-APPROACH-CLASSIFICATION.json',result['functional_approach'])
    parent=read(trial/'capture/result.json')
    if (not result['passed'] or parent['failure'] is not None or not parent['execution_complete'] or parent['cleanup_errors']):
        raise ValueError('Whole current protocol/performance did not pass')
    profile=read(trial/'profile/PROFILE.json');replay=read(trial/'replay/ACTUAL-CONTROLLER-REVIEW.json')
    return put(trial/'WORK-SEQUENCE-PERFORMANCE.json',dict(passed=True,at=time.monotonic(),source=ref(__file__),
        contract=contract_reference,trial=c['active_trial'],family=c['family'],parameters=c['active_parameters'],
        scoring_result=result,functional_release= functional_review,functional_release_requirement=c['functional_release_requirement'],original_aggregate=ref(trial/'ORIGINAL-WORK-SEQUENCE-AGGREGATE.json'),functional_held=held_review,functional_approach=approach_review,functional_held_requirement=c['functional_held_requirement'],held_fine_observation_passed=result['held_fine_observation_passed'],A_fine_hold_observation_passed=result['functional_held']['A_fine_hold_observation_passed'],C_fine_hold_observation_passed=result['functional_held']['C_fine_hold_observation_passed'],strict_C_quiescent_fixture_passed=result['functional_held']['strict_C_quiescent_fixture_passed'],release_fine_observation_passed=result['fine_precision_passed'],combined_fine_observation_passed=result['combined_fine_observation_passed'],acceptance_scope='bounded_master_and_input_held_and_moving_release_with_separate_AC_fine_observations',evidence=runs,actual_controller_pairs=replay['result']['baseline_pairs'],
        maximum_request_error=replay['result']['maximum_request_error'],normal_restoration_complete=True,
        original_numeric_scores_unchanged=True,representative_credit=0,lightness_pair_credit=0,damping_comparison_credit=0,
        time_temperature_aggregation_pending=True,whole_sequence_qualified=False,goal_complete=False))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--contract',required=True);p.add_argument('--sha256',required=True);a=p.parse_args()
    print(json.dumps(score(dict(path=a.contract,sha256=a.sha256))))
