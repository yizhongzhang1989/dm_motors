"""Direct-held gates with separately recorded original and composed release results."""
from pathlib import Path
from workflow_common import read,ref,module,checked
from held_runtime_assessment import assess_runtime


def assess(trial,c):
    t=Path(trial)
    raw=read(t/'PHYSICAL-REVIEW.json');primary=read(t/'PRIMARY-PERFORMANCE.json')
    held=read(t/'HELD.json');approach=read(t/'APPROACH.json');loaded=read(t/'LOADED-INPUT.json')
    replay=read(t/'replay/ACTUAL-CONTROLLER-REVIEW.json')
    parent=read(t/'capture/result.json');source=read(t/'capture/producer-summary.json')
    profile=read(t/'profile/PROFILE.json');audit=read(t/'restoration/completed/AUDIT.json')
    rest=read(t/'ACTUAL-RESTORATION-RUN.json');retired=read(t/'task/CONTROLLER-RETIRED.json')
    terminal=read(t/'task/TERMINAL.json')
    if (profile['controller']!=c['controller'] or profile['parameter_reference']!=c['active_parameters']
            or read(t/'PARAMETERS.json')!=read(c['active_parameters'])):
        raise ValueError('Direct-held profile/controller/parameters do not match the admitted case')
    checks=dict(
        raw_protocol=raw['protocol_passed'] and raw['normal_interval_qualified'],
        controller_replay=replay['passed'] and replay['reused_from']==c['controller_replay']
            and all(replay['result'][k]==0 for k in ('maximum_request_error','changed_axis_targets','rejected_pairs')),
        nearface_loading=approach['nearface_loading_qualified'],
        strict_stationary_loaded_hold=held['strict_quiescent_fixture_supported'],
        loaded_contact=held['held_contact_supported'] and held['current_contact_response_supported'],
        loaded_until_removal=loaded['passed'] and primary['loaded_input']['passed'],
        normal_restoration=rest['returncode']==0 and rest['child_exit_confirmed']
            and audit['passed'] and audit['all_ABC_actual_disabled']
            and audit['observed_enable_frames']==0 and audit['observed_force_frames']==0,
        owned_retired_and_alloff=retired['exited'] and terminal['parent_exited']
            and all(row['exited'] for row in terminal['owned']),
        runtime_complete=parent['execution_complete'] and parent['failure'] is None
            and parent['cleanup_errors']==[] and source['success'] and source['static_guard_failure_mask']==0)
    build=read(c['evaluator_build']);hp=Path(c['evaluator_build']['path']).parent/'direct_loaded_evaluation.py'
    if ref(hp) not in build['files']:raise ValueError('Unpinned selected held evaluation helper')
    helper=module('current_held_evaluation',hp)
    policy=build['native_alignment'];helper.validate_native_alignment_policy(policy)
    composed=helper.composed_component()
    functional=composed.aggregate(primary['release'])
    def canonical_report(value):
        return dict(value,observations=sorted(value['observations'],key=lambda x:(x['origin'],x['channel'])))
    functional=canonical_report(functional)
    if canonical_report(primary['functional_release'])!=functional or primary['functional_definition_policy']!=policy:
        raise ValueError('Exact predeclared composed release result required')
    original_checks=dict(checks);scores={}
    for origin,result in primary['release'].items():
        for kind,score in result['scores'].items():
            key=origin+'_'+kind
            original_checks[key]=score['eligible'] and score['status']=='passed' and all(v['passed'] for v in score['recovery'].values())
            fs=result['functional_scores'][kind]
            checks[key]=fs['eligible'] and fs['status']=='passed' and fs['numerical_passed']
            scores[key]={axis:row['metrics'] for axis,row in score['recovery'].items()}
    if len(scores)!=4:
        raise ValueError('Four original release origin/precision scores required')
    end=max(r['origin']+5 for r in primary['release'].values())
    checks['retirement_after_complete_observation']=all(v['first']>end for v in raw['post_retirement_invalid_position'].values())
    load=held['held']['mean_load'];tail=primary['loaded_contact_tail']
    checks['original_load_blocks']=load['total_blocks']==30 and load['good_blocks']>=27
    checks['observed_loaded_tail']=tail['passed'] and tail['reported_tail_fraction']>=.9 and not tail['uses_postzero_samples'] and not tail['extrapolates_to_zero']
    runtime=assess_runtime(t,c)
    checks['runtime_withdrawal_and_original_deadlines']=runtime['passed']
    original_checks.update({k:v for k,v in checks.items()if k not in original_checks})
    checks['composed_release_aggregate']=functional['eligible'] and functional['functional_release_passed']
    return dict(passed=all(checks.values()),checks=checks,release_scores=scores,runtime=runtime,
        original_checks=original_checks,original_strict_passed=all(original_checks.values()),
        functional_release=functional,functional_definition_policy=policy,
        actual_controller_pairs=replay['result']['baseline_pairs'],mean_load_good_blocks=load['good_blocks'],
        reported_loaded_tail_fraction=tail['reported_tail_fraction'],
        original_sources=[ref(t/n) for n in ('PHYSICAL-REVIEW.json','HELD.json','APPROACH.json','LOADED-INPUT.json',
            'PRIMARY-PERFORMANCE.json','replay/ACTUAL-CONTROLLER-REVIEW.json','ACTUAL-RESTORATION-RUN.json',
            'restoration/completed/AUDIT.json','task/CONTROLLER-RETIRED.json','task/TERMINAL.json')],
        scope='Strict direct-held contact through removal plus four composed functional recovery scores and exact saved runtime withdrawal. Original relative synchrony scores retained separately. No complete-cycle, free-burden, physical stiffness or repeatability credit.',
        complete_cycle_credit=0,repeatability_credit=0,hardware_admission=False)
