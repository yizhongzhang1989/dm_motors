"""Immutable binding for the selected complete contact cycle; read-only."""
import argparse
import json
from pathlib import Path

from build_unloaded_runtime import reference as ref
from unloaded_runtime_context import read as read_ref, checked, profile_scope, COMPLETE_K200_ID, COMPLETE_K200_IDS, COMPLETE_K200_CAUSAL_ID, COMPLETE_K200_CAUSAL_IDS, COMPLETE_K200_BOUNDED_ID, BOUNDED_CONTACT_IDS, COMPLETE_FIXED_HOLD_ID
from direct_loaded_evaluation import read, put, replay_arguments, validate_native_alignment_policy
from unloaded_runtime_context import validate_controller
from selected_controller_replay import for_build as replay_for_build


def load(role, source):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evaluation', required=True)
    parser.add_argument('--evaluation-sha256', required=True)
    args = parser.parse_args()
    selected = dict(path=args.evaluation, sha256=args.evaluation_sha256)
    c = read_ref(selected)
    p = read_ref(c['profile'])
    protocol, face = profile_scope(p)
    if (c.get('schema') != 1 or c.get('hardware_admission') is not False
            or type(c.get('software_fixture')) is not bool
            or p['profile_id'] not in COMPLETE_K200_IDS or p['role'] != 'active'
            or c['trial'] != p['task_id']):
        raise ValueError('Exact complete K200 evaluation scope required')
    build = read_ref(c['evaluator_build'])
    controller_digest = validate_controller(p)
    replay_ref, replay_data = replay_for_build(build, Path(c['workspace']), controller_digest)
    if c.get('controller_replay') != replay_ref:
        raise ValueError('Evaluation controller/replay binding differs')
    if build.get('profile_id', COMPLETE_K200_ID) != p['profile_id']:
        raise ValueError('Evaluator release policy differs from selected profile')
    runtime = read_ref(c['runtime_build'])
    if p['profile_id'] in BOUNDED_CONTACT_IDS:
        if p.get('source_bundle') != runtime.get('source_bundle'):
            raise ValueError('Bounded source belongs to another selected runtime')
        for item in read_ref(p['source_bundle']).values():
            checked(item)
    if p['profile_id'] in COMPLETE_K200_CAUSAL_IDS and build.get('runtime_build') != c['runtime_build']:
        raise ValueError('Causal evaluator observer dependency belongs to another runtime')
    if build['evaluators'].get(role) != ref(source):
        raise ValueError('Scorer is outside the selected frozen package')
    for item in build['files']:
        checked(item)
    for item in read_ref(p['recorder_pins'])['files']:
        checked(item)
    task, trial, capture, workspace = (Path(c[k]) for k in (
        'task_directory', 'trial_directory', 'capture_directory', 'workspace'))
    if not all(p.is_absolute() for p in (task, trial, capture, workspace)):
        raise ValueError('Absolute task and capture locations required')
    m = read_ref(c['measurement'])
    contract = read_ref(c['scoring_contract'])
    epoch = read_ref(c['registered_epoch'])
    parameters = read_ref(p['parameter_reference'])
    if (m['profile_id'] != p['profile_id'] or m['plan'] != p['plan']
            or m['parameters'] != parameters or m['protocol'] != protocol
            or m['registered_native_epoch_path'] != c['registered_epoch']['path']
            or ref(trial/'MEASUREMENT-PLAN001.json') != c['measurement']
            or epoch['reference'] != m['registered_native_reference']
            or contract['profile'] != c['profile'] or contract['parameters'] != p['parameter_reference']
            or m['stiffness'] != parameters['stiffness']
            or m['spring_HF_stiffness'] != parameters['stiffness']*parameters['spring_high_frequency_ratio']
            or m['contact_hold_window'] != [12., 15.] or m['free_windows'] != [[21., 25.5]]
            or m['free_response_window'] != [21., 25.5] or m['requested_A_stroke'] != .27
            or m['nominal_speed'] != .06 or m['metric_window_seconds'] != 5.):
        raise ValueError('Complete-cycle measurement, windows, parameters or registration differs')
    if p['profile_id'] == COMPLETE_FIXED_HOLD_ID:
        geometry = read_ref(p['model_selection'])['geometry']
        if m.get('source_hold_policy') != geometry['hold_reference_policy']:
            raise ValueError('Fixed hold measurement policy differs from selected input')
    causal = p['profile_id'] in COMPLETE_K200_CAUSAL_IDS
    if (m['release_event_selected_online'] is not causal
            or m['release_kind'] != ('causal_event_moving_after_contact' if causal else 'fixed_endpoint_moving_after_contact')
            or (causal and (m.get('release_selection_window') != [25.55,25.9] or m.get('latest_fallback_seconds') != 26.))):
        raise ValueError('Release policy differs from the selected complete profile')
    admission = read(task/'ROOT-ADMISSION001.json')
    required = [selected, c['measurement'], c['scoring_contract'], c['registered_epoch'],
                c['approach_contract'], c['free_contract'], c['motion_contract'],
                c['evaluator_build'], build['native_alignment'], replay_ref]
    for item in required:
        checked(item)
        if item not in admission['ingress_files']:
            raise ValueError('Complete-cycle scoring inputs were not pinned before GO')
    if not 0 <= c['at'] < admission['at']:
        raise ValueError('Evaluation must precede final admission')
    policy = validate_native_alignment_policy(build['native_alignment'])
    if m['native_release_alignment'] != build['native_alignment'] or policy['at'] >= admission['at']:
        raise ValueError('Native observation method must be declared before GO')
    if not c['software_fixture']:
        base = read(task/'TASK-CONFIG.json')
        if (p.get('provenance', {}).get('software_fixture') or epoch.get('synthetic_fixture_only')
                or epoch.get('software_fixture') or base['runtime_profile'] != c['profile']
                or base['runtime_build'] != c['runtime_build'] or base['trial_id'] != c['trial']):
            raise ValueError('Actual task, profile and evaluation scope differ')
    root = Path(c['evaluator_build']['path']).parent
    repo = Path('/home/robot/Documents/dm_motors')
    return dict(workspace=workspace, root=workspace.parent, repository=repo, tools=root,
        task=task, phase=root, trial_directory=trial, capture_directory=capture, trial=c['trial'],
        supervisor=Path(c['runtime_build']['path']).parent/'active/supervisor', helpers=root,
        helper_closure=Path(build['helper_closure']['path']),
        scoring_contract=Path(c['scoring_contract']['path']), approach_contract=Path(c['approach_contract']['path']),
        free_contract=Path(c['free_contract']['path']), motion_contract=Path(c['motion_contract']['path']),
        physical_intent=task/'PHYSICAL-INTENT.json', replay_directory=trial/'replay',
        parameters=parameters, native_alignment=build['native_alignment'],
        full_context_fixture=Path(build['full_context_fixture']['path']),
        replay_arguments=replay_arguments(parameters),
        controller_replay=replay_ref, replay_consumer_data=replay_data,
        source_bundle=p.get('source_bundle'), source_clearance=p['clearance'])
