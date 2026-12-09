"""Original complete-cycle gates with separately declared functional observations.

Numeric scorers and archived results remain intact. This is acceptance
aggregation only; it never constructs commands or admits hardware.
"""
from pathlib import Path
import sys,copy
Q=Path(__file__).resolve().parent
sys.path[:0]=[str(Q),str(Q/'adapters')]
from workflow_common import read,ref,checked,module
from release_classification import assess as classify_release


def require_scope(c,source_started,*,retrospective=False):
    for key,name in [('functional_release_requirement','FUNCTIONAL-RELEASE-REQUIREMENT.json'),('functional_release_classifier','release_classification.py'),('functional_aggregate','functional_aggregate.py'),('functional_held_requirement','FUNCTIONAL-HELD-REQUIREMENT.json')]:
        if c.get(key)!=ref(Q/name):raise ValueError('Exact predeclared functional scope required: '+key)
    release=read(c['functional_release_requirement']);held=read(c['functional_held_requirement'])
    if c.get('functional_held_classifier')!=held['classifier']:raise ValueError('Selected held classifier differs')
    checked(c['functional_held_classifier'])
    if (c.get('original_scores_preserved')is not True or release['version']!='moving_release_functional_and_fine_precision_v1'
        or held['version']!='functional_bounded_master_and_input_hold_with_fine_observation_v2' or held['old_results_requalified']is not False):
        raise ValueError('Original scores and exact functional policy versions required')
    if retrospective:
        if c.get('software_fixture')is not True or c.get('hardware_admission')is not False:raise ValueError('Retrospective classification cannot be actual admission')
    elif (c.get('software_fixture')is not False or c.get('hardware_admission')is not True
        or not max(release['at'],held['at'])<=c['phase_start']<source_started):
        raise ValueError('Both functional requirements must precede phase and actual source')
    return held


def classify_approach(approach,held,family):
    original=approach['score']['checks'];required={'start_outside_loaded_reference','master_loading_resolved','slave_loading_resolved','connected_input_loading_resolved','independently_qualified_held_contact','raw_coverage','actual_control_requests'}
    if family=='positive':required.add('resolved_free_start')
    elif family!='negative':raise ValueError('Selected contact family required')
    if set(original)!=required or any(type(v)is not bool for v in original.values()):raise ValueError('Complete original approach checks required')
    if approach['score']['passed']is not all(original.values()):raise ValueError('Original approach score/checks differ')
    checks={k:v for k,v in original.items()if k!='independently_qualified_held_contact'}
    checks['independently_qualified_bounded_held_response']=held['functional_bounded_hold_passed']
    if family=='negative':
        if approach['approach_from_resolved_free_space_qualified']is not False:raise ValueError('Original near-face-only scope required')
        name='functional_nearface_loading';passed=all(checks.values())
    else:
        checks['original_initial_free_geometry']=approach['initial_free_geometry_verified']
        name='functional_resolved_free_approach';passed=all(checks.values())
    return dict(passed=passed,check_name=name,checks=checks,original_checks=dict(original),original_passed=approach['score']['passed'],dependent_held_conjunction_only_changed=True,original_scores_modified=False,numerical_thresholds_changed=False,nearface_is_not_first_touch_calibration=True,new_physical_qualification_credit=0,hardware_admission=False)


def assess(trial,contract,*,retrospective=False):
    trial=Path(trial);c=contract
    require_scope(c,read(trial/'capture/producer-summary.json')['started'],retrospective=retrospective)
    held_module=module('declared_bounded_held_classifier',checked(c['functional_held_classifier']))
    held=held_module.assess(read(trial/'HELD.json'))
    approach=classify_approach(read(trial/'APPROACH.json'),held,c['family'])
    source=checked(c['negative_aggregate']if c['family']=='negative'else c['positive_aggregate']);code=source.read_text();seen=[]
    def apply(checks,primary):
        if seen:raise ValueError('One aggregate evaluation only')
        original=copy.deepcopy(checks);value=classify_release(primary)
        checks['fixed_following_release_caps']=value['original_absolute_numeric_caps_passed']and value['functional_release_passed']
        checks['four_complete_release_scores']=value['functional_release_passed']
        old_approach='resolved_negative_nearface_loading'if c['family']=='negative'else'resolved_free_approach'
        if 'original_held_and_C_quiescence'not in checks or old_approach not in checks:raise ValueError('Original held/approach conjunctions missing')
        del checks['original_held_and_C_quiescence'];del checks[old_approach]
        checks['functional_bounded_held_response']=held['functional_bounded_hold_passed']
        checks[approach['check_name']]=approach['passed']
        allowed={'fixed_following_release_caps','four_complete_release_scores','original_held_and_C_quiescence',old_approach}
        if any(checks[k]!=v for k,v in original.items()if k not in allowed):raise ValueError('A non-observation aggregate gate changed')
        seen.append((original,value))
    needle='assert all(checks.values()),checks'
    if code.count(needle)!=1:raise ValueError('Unexpected original aggregate shape')
    if c['family']=='negative':
        code=code.replace('    '+needle,'    _apply_observation_scope(checks,p)\n    '+needle)
        namespace={'__file__':str(source),'__name__':'declared_functional_negative_aggregate','_apply_observation_scope':apply}
        exec(compile(code,str(source),'exec'),namespace);result=namespace['assess'](trial)
    elif c['family']=='positive':
        if code.count('review=put(D/')!=1:raise ValueError('Unexpected original aggregate boundary')
        code=code.split('review=put(D/')[0].replace(needle,'_apply_observation_scope(checks,p)\n'+needle)
        old=sys.argv;sys.argv=[str(source),str(trial.parent)]
        namespace={'__file__':str(source),'__name__':'declared_functional_positive_aggregate','_apply_observation_scope':apply}
        try:exec(compile(code,str(source),'exec'),namespace)
        finally:sys.argv=old
        result=dict(passed=all(namespace['checks'].values()),checks=namespace['checks'],release_checks=namespace['release_checks'],release_latency_ms=namespace['latency'])
    else:raise ValueError('Selected original family required')
    if len(seen)!=1:raise ValueError('Functional classifiers did not run')
    original,value=seen[0]
    result.update(original_checks=original,functional_release=value,functional_held=held,functional_approach=approach,
        original_sources=[ref(source),ref(Q/'release_classification.py'),ref(Q/'FUNCTIONAL-RELEASE-REQUIREMENT.json'),ref(Q/'FUNCTIONAL-HELD-REQUIREMENT.json'),c['functional_held_classifier']],
        original_numeric_scores_preserved=True,fine_precision_passed=value['fine_output_precision_passed'],held_fine_observation_passed=held['combined_AC_fine_hold_observation_passed'],combined_fine_observation_passed=value['fine_output_precision_passed']and held['combined_AC_fine_hold_observation_passed'],
        original_aggregate_passed=all(original.values()),acceptance_aggregation_changed=True,
        retrospective=retrospective,new_physical_qualification_credit=0,hardware_admission=False)
    return result
