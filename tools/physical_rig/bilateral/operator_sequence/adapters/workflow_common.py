"""Finite work-sequence selection, accounting and exact file bindings."""
from pathlib import Path
import copy, hashlib, importlib.util, json, os, sys, time
from operator_cancellation import require_running

HERE = Path(__file__).resolve().parent
PREPARATION = HERE.parent
WORKSPACE = PREPARATION.parent
STATUS = Path('/home/robot/Documents/dm_motors/docs/bilateral-current-status.json')
PACKAGES = PREPARATION/'REMAINING-FAMILIES-v2.json'
REQUESTS = PREPARATION/'REMAINING-REQUESTS-v2.json'


def ref(path):
    path = Path(path).resolve()
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def checked(value):
    if ref(value['path']) != value:
        raise ValueError('Changed selected file: '+value['path'])
    return Path(value['path'])


def read(value):
    return json.loads((checked(value) if isinstance(value, dict) else Path(value)).read_text())


def put(path, value):
    with Path(path).open('x') as stream:
        json.dump(value, stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write('\n')
    return ref(path)


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    value = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(value)
    return value


def selection(contract_reference):
    c = read(contract_reference)
    if c['family_packages'] != ref(PACKAGES) or c['sequence_requests'] != ref(REQUESTS):
        raise ValueError('Selected complete-cycle families and requests required')
    for key,name in [('functional_release_requirement','FUNCTIONAL-RELEASE-REQUIREMENT.json'),('functional_release_classifier','release_classification.py'),('functional_aggregate','functional_aggregate.py')]:
        if c[key]!=ref(PREPARATION/name):raise ValueError('Exact predeclared functional release policy required')
    if c['functional_held_requirement']!=ref(PREPARATION/'FUNCTIONAL-HELD-REQUIREMENT.json'):raise ValueError('Exact prospective held policy required')
    held_policy=read(c['functional_held_requirement'])
    if c['functional_held_classifier']!=held_policy['classifier'] or held_policy['version']!='functional_bounded_master_and_input_hold_with_fine_observation_v2' or held_policy['at']>c['phase_start']:
        raise ValueError('Held classifier or prospective policy time differs')
    checked(c['functional_held_classifier'])
    if c['original_scores_preserved']is not True:raise ValueError('Original score preservation required')
    family = read(c['family_packages'])['families'][c['family']]
    if c['family']=='direct_held':
        if c['active_parameters']['sha256'] not in {s['parameters']['sha256'] for s in family['fixed_settings']}:
            raise ValueError('Direct held requires one of the three prequalified fixed parameter maps')
        if (c['held_aggregate']!=ref(HERE/'held_case_assessment.py')
                or c['held_runtime_requirements']!=ref(PREPARATION/'HELD-RUNTIME-REQUIREMENTS.json')):
            raise ValueError('Exact independent strict held and withdrawal assessment required')
    rows = [r for r in read(c['sequence_requests'])['requests'] if r['index'] == c['case_index']]
    if len(rows) != 1:
        raise ValueError('One declared sequence case required')
    if c['family']=='negative':
        variant_ref=family['source_variant'];variant=read(variant_ref);package=read(variant['package'])
        if family['producer']!=variant['binary'] or package['binary']!=variant['binary'] or family['projection_source']!=variant['package']:
            raise ValueError('Outer negative producer/variant/package identity differs')
        for key in ['selected_runtime','selected_owner','selected_lifecycle','selected_evaluation','installation']:
            if read(family[key]).get('source_variant')!=variant_ref:
                raise ValueError('Outer negative source variant differs: '+key)
        checked(family['producer'])
    request = rows[0]
    if (request['trial'] != c['active_trial'] or request['family'] != c['family']
            or request['parameters'] != c['active_parameters']
            or request['operating_parameters'] != c['operating_parameters']):
        raise ValueError('Case does not match its frozen operating request')
    for key, selected in [('runtime_build','selected_runtime'), ('owner_bundle','selected_owner'),
            ('lifecycle_bundle','selected_lifecycle'), ('evaluator_build','selected_evaluation'),
            ('installation','installation'), ('controller','controller'), ('controller_replay','controller_replay')]:
        if c[key] != family[selected]:
            raise ValueError('Case package mismatch: '+key)
        checked(c[key])
    if c['selected_tooling'] != family['tooling']:
        raise ValueError('Case tooling differs from selected family')
    for item in c['source_refs']:
        checked(item)
    for path in HERE.glob('*.py'):
        if ref(path) not in c['source_refs']:
            raise ValueError('Unpinned execution adapter: '+path.name)
    # Required again after exec; parent interpreter import paths do not persist.
    sys.path[:0] = [c['selected_tooling'], str(checked(family['scoring_binding']).parent)]
    import operating_admission as operating
    values = operating.profile_parameters(dict(profile_id=family['profile_id'], role='active',
        task_id=c['active_trial'], controller=c['controller'], parameter_reference=c['active_parameters'],
        provenance=dict(operating_parameters=c['operating_parameters'])))
    if values != read(c['active_parameters']):
        raise ValueError('Selected operating request was not fully validated')
    if (c['maximum_AB_calls'] != 1 or c['maximum_B_calls'] != 0 or c['maximum_AC_calls'] != 0
            or c['automatic_retry'] is not False or c['maximum_physical_calls'] != 1
            or c['release_observation_s'] != 5 or c['held_12s_qualification_transferred'] is not False):
        raise ValueError('One complete moving-release cycle, no retry, required')
    directory = Path(contract_reference['path']).parent
    if c['case_directory'] != str(directory) or c['closed_marker'] != str(directory/'CLOSED.json'):
        raise ValueError('Case paths must be exact')
    return c, family, directory


def admission(contract_reference, *, recovery=False):
    c, family, directory = selection(contract_reference)
    sequence = read(c['sequence_plan'])
    root = Path(c['sequence_plan']['path']).parent
    if (c.get('hardware_admission') is not True or c.get('software_fixture') is not False
            or sequence.get('hardware_admission') is not True or sequence.get('software_fixture') is not False):
        raise ValueError('Software preparation cannot admit hardware')
    if not recovery:
        require_running(root)
        now = time.monotonic()
        if ((root/'CLOSED.json').exists() or (directory/'CLOSED.json').exists()
                or (root/'SEQUENCE-FAILURE.json').exists() or now >= c['preparation_deadline']
                or now+600 >= c['phase_deadline'] or c['phase_deadline'] != sequence['phase_deadline']):
            raise ValueError('Sequence closed, failed or outside original finite clock')
        state = read(STATUS)
        if not state['work_in_progress'] or state['active_phase'] != str(root):
            raise ValueError('Sequence is not the active current phase')
        if state['current_work_sequence_case'] != c['case_index']:
            raise ValueError('Case is not the sole current work item')
    return c, family, directory


def ordinal(c):
    value = c['active_physical_invocation']
    if (type(value) is not int or type(c['prior_physical_invocations']) is not int
            or value != c['prior_physical_invocations']+1):
        raise ValueError('Bind the next actual count after completed positioning')
    return value


def count_state(state, c):
    value = ordinal(c)
    if state['physical_parent_invocations'] != value-1 or state['physical_motion_invocations'] != value-1:
        raise ValueError('Current physical counter differs')
    after = copy.deepcopy(state)
    attempt = state['candidate_physical_attempts']+1
    after.update(active_trial=c['active_trial'], active_task='One '+c['family']+' work-sequence cycle',
        physical_parent_invocations=value, physical_motion_invocations=value,
        candidate_physical_attempts=attempt, current_candidate_attempts=attempt,
        work_sequence_physical_attempts=state.get('work_sequence_physical_attempts',0)+1,
        all_axes_disabled=False, normal_restoration_complete=False, performance_scoring_pending=True)
    after['current_acceptance']['physical_attempts'] = attempt
    # No representative/passive/damping/release credit and no old issue reset.
    allowed = {'active_trial','active_task','physical_parent_invocations','physical_motion_invocations',
        'candidate_physical_attempts','current_candidate_attempts','work_sequence_physical_attempts',
        'all_axes_disabled','normal_restoration_complete','performance_scoring_pending','current_acceptance'}
    if any(after[k] != state[k] for k in state if k not in allowed):
        raise ValueError('Counting changed unrelated history')
    before_acceptance = copy.deepcopy(state['current_acceptance'])
    before_acceptance['physical_attempts'] = attempt
    if after['current_acceptance'] != before_acceptance:
        raise ValueError('Counting granted acceptance credit')
    return after


def startup_environment(trial, profile_reference, current_binding=None):
    prepared = read(Path(trial)/'startup/PREPARATION.json')
    config = read(prepared['configuration'])
    p = read(profile_reference)
    if config['purpose'] != 'startup' or config['runtime_profile'] != profile_reference:
        raise ValueError('Exact completed startup/profile required')
    env = read(prepared['environment'])
    required = dict(DM_UNLOADED_PROFILE=profile_reference['path'],
        DM_UNLOADED_PROFILE_SHA256=profile_reference['sha256'],
        DM_UNLOADED_LIFECYCLE_CONFIG=prepared['configuration']['path'],
        DM_UNLOADED_LIFECYCLE_CONFIG_SHA256=prepared['configuration']['sha256'])
    if any(env.get(k) != v for k,v in required.items()) or env.get('LD_PRELOAD'):
        raise ValueError('Use exact post-startup task environment')
    if current_binding is not None:
        if current_binding != ref(Path(config['paths']['binding'])/'COMPLETED.json'):
            raise ValueError('Core belongs to another startup')
        core = read(current_binding)
        if (core.get('candidate_installed') is not True or core.get('original_recovered') is not False
                or not core['completed'] or not core['no_enable_requested'] or core['motion_admitted'] is not False
                or core['C_plan'] != p['plan'] or core['recovery_binding'] != config['current_binding']):
            raise ValueError('Successful disabled startup with exact source plan required')
    return prepared['environment']
