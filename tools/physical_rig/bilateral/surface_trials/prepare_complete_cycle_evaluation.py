"""Bind full-window selected contact evaluation before GO; file operations only."""
from pathlib import Path
import time

from build_unloaded_runtime import reference as ref
from prepare_unloaded_profile import put
from unloaded_runtime_context import read, checked, profile_scope, COMPLETE_K200_ID, COMPLETE_K200_IDS, COMPLETE_K200_CAUSAL_ID, COMPLETE_K200_CAUSAL_IDS, COMPLETE_K200_BOUNDED_ID, BOUNDED_CONTACT_IDS, COMPLETE_FIXED_HOLD_ID
from prepare_loaded_evaluation import require_current_epoch
from unloaded_runtime_context import validate_controller
from selected_controller_replay import for_build as replay_for_build


def prepare(*, output, task_directory, capture_directory, workspace, profile_ref,
            runtime_build, evaluator_build, current_binding, entry_fresh,
            registered_epoch, software_fixture=False):
    output, task, workspace = Path(output), Path(task_directory), Path(workspace)
    p = read(profile_ref)
    protocol, face = profile_scope(p)
    build = read(evaluator_build)
    replay_ref, _ = replay_for_build(build, workspace, validate_controller(p))
    read(runtime_build)
    if p['profile_id'] not in COMPLETE_K200_IDS or p['role'] != 'active':
        raise ValueError('Selected complete K200 profile required')
    if build.get('profile_id', COMPLETE_K200_ID) != p['profile_id']:
        raise ValueError('Complete-cycle evaluator belongs to another release profile')
    if p['profile_id'] in COMPLETE_K200_CAUSAL_IDS and build.get('runtime_build') != runtime_build:
        raise ValueError('Causal evaluator observer dependency belongs to another runtime')
    if (task/'PHYSICAL-INTENT.json').exists():
        raise ValueError('Scoring must precede all task motion')
    if type(software_fixture) is not bool or bool(p.get('provenance', {}).get('software_fixture')) != software_fixture:
        raise ValueError('Explicit matching fixture scope required')
    for item in build['files']:
        checked(item)
    old = workspace/'session1587-positive-P82-interval-cycle001'
    template = ref(old/'AB771/MEASUREMENT-PLAN001.json')
    m = read(template)
    epoch = read(registered_epoch)
    checked(current_binding)
    checked(entry_fresh)
    if not software_fixture:
        require_current_epoch(epoch, current_binding, m['registered_native_reference'])
        if read(current_binding)['C_plan'] != p['plan']:
            raise ValueError('Actual core uses another source plan')
    helper = Path(evaluator_build['path']).parent
    parameters = read(p['parameter_reference'])
    approach = read(ref(old/'NEARFACE-APPROACH-CONTRACT001.json'))
    approach.update(at=time.monotonic(), only_trial=p['task_id'],
        criterion=ref(helper/'nearface_approach.py'), held_window=[12.,15.],
        initial_free_space_required=True, initial_free_clearance=.15, hardware_admission=False)
    approach_ref = put(output/'APPROACH-CONTRACT.json', approach)
    free = read(ref(old/'RETAINED-FREE-WINDOW-SCOPE001.json'))
    free.update(at=time.monotonic(), only_trial=p['task_id'], hardware_admission=False)
    free_ref = put(output/'FREE-CONTRACT.json', free)
    motion = read(ref(old/'CONTEXT-CONTRACT001.json'))
    motion.update(at=time.monotonic(), only_trial=p['task_id'],
        criterion=ref(helper/'saved_causal_c_motion.py'),
        scope=('Causal25.55..25.9s selection with26s latest fallback; actual applied C input and three-axis motion independently assessed.'
               if p['profile_id'] in COMPLETE_K200_CAUSAL_IDS else
               'Fixed26s endpoint with independent applied C input and full three-axis motion classification; clock alone supplies neither.'),
        hardware_admission=False)
    motion_ref = put(output/'MOTION-CONTRACT.json', motion)
    for key in ('prior_prospective_measurement','performance_primary_script','held_integration_qualification_path',
                'held_integration_qualification','pose_local_entry_reference','pose_local_entry_helper',
                'positive_entry_binding','positive_entry_checker','load_profile_qualification',
                'source_spec','selector_qualification','causal_software','causal_cohort'):
        m.pop(key, None)
    m.update(at=time.monotonic(), template=template, profile_id=p['profile_id'], protocol=protocol,
        scope='One selected complete contact-unloading-free-following-moving-release cycle; original whole windows and thresholds. The historical profile ID identifies the input, while parameter_reference identifies stiffness and damping.',
        plan=p['plan'], source_profile=p['source_profile'], parameter_reference=p['parameter_reference'],
        parameters=parameters, stiffness=parameters['stiffness'],
        spring_HF_stiffness=parameters['stiffness']*parameters['spring_high_frequency_ratio'],
        entry=entry_fresh, registered_native_epoch_path=registered_epoch['path'],
        registered_native_reference=epoch['reference'],
        held_variableD_formula=ref(helper/'window_load_variable_d.py'),
        held_assessment=ref(helper/'held_assessment_variable_d.py'),
        release_excitation_classifier=ref(helper/'causal_release_excitation_scope.py'),
        absolute_performance_cap=ref(helper/'absolute_performance_caps.py'),
        applied_C_context_contract=motion_ref, free_geometry_scope=free_ref,
        source_gains=dict(P_code=82,D_code=1638,velocity=0.,feedforward=0.),
        motion_windows=[[1.,10.],[15.5,26.]], command_stationary_windows=[[0.,1.],[10.,15.5]],
        approach_input_window=[1.,10.], free_windows=[[21.,25.5]], free_response_window=[21.,25.5],
        requested_A_stroke=.27, nominal_speed=.06, additional_loading=.06, return_end=21.,
        release_kind='fixed_endpoint_moving_after_contact', release_event_selected_online=False,
        actual_moving_evidence_required=True, native_release_alignment=build['native_alignment'],
        input_entry_geometry=read(p['model_selection'])['geometry'],
        measurement_context='Actual 12..15s loaded hold, full21..25.5s free leg, fixed26s removal, raw moving-input eligibility, both zero/disabled origins and four complete5s scores.',
        software_fixture=software_fixture, hardware_admission=False, full_representative_credit=0)
    if p['profile_id'] in COMPLETE_K200_CAUSAL_IDS:
        m.update(release_kind='causal_event_moving_after_contact', release_event_selected_online=True,
            release_selection_window=[25.55,25.9], latest_fallback_seconds=26.,
            measurement_context='Actual12..15s loaded hold, full21..25.5s free leg, causal25.55..25.9s withdrawal or26s fallback; raw moving eligibility and four complete5s scores.')
    if p['profile_id'] in BOUNDED_CONTACT_IDS:
        if p.get('source_bundle') != read(runtime_build).get('source_bundle'):
            raise ValueError('Bounded measurement requires the selected source bundle')
        m.update(source_bundle=p['source_bundle'],
            source_gains=dict(P_schedule=read(p['model_selection'])['geometry']['source_gain_schedule'],
                              D_code=1638, velocity=0., feedforward=0.),
            nominal_command_stationary_windows=m.pop('command_stationary_windows'),
            source_position_projection='Nearest feasible encoded reference within measured/requested segment',
            source_working_envelope_Nm=.65, source_independent_guard_Nm=.7,
            actual_source_projection_audit_required=True)
        if p['profile_id'] == COMPLETE_FIXED_HOLD_ID:
            m.update(source_hold_policy=read(p['model_selection'])['geometry']['hold_reference_policy'],
                source_position_projection='Project max(first published projected reference at10s, nominal reference); commit hold state only after publication.')
    contract = put(output/'SCORING-CONTRACT.json', dict(at=time.monotonic(),
        objective='Complete selected contact, unload, free following, moving release; all required facets must pass.',
        profile=profile_ref, parameters=p['parameter_reference'], approach=approach_ref,
        free=free_ref, motion=motion_ref, native_alignment=build['native_alignment'],
        require_strict_C_quiescence_report=True, require_actual_moving_input=True,
        require_full_free_window=True, require_four_complete_release_scores=True,
        lightness_qualification_claimed=False, hardware_admission=False))
    measurement = put(output/'MEASUREMENT-PLAN001.json', m)
    evaluation = put(output/'EVALUATION.json',dict(schema=1,at=time.monotonic(),trial=p['task_id'],
        workspace=str(workspace),task_directory=str(task.resolve()),trial_directory=str(output.resolve()),
        capture_directory=str(Path(capture_directory).resolve()), runtime_build=runtime_build,
        profile=profile_ref,evaluator_build=evaluator_build,measurement=measurement,
        controller_replay=replay_ref,
        scoring_contract=contract,registered_epoch=registered_epoch,approach_contract=approach_ref,
        free_contract=free_ref,motion_contract=motion_ref,software_fixture=software_fixture,hardware_admission=False))
    return dict(evaluation=evaluation,measurement=measurement,contract=contract,approach=approach_ref,
        admission_inputs=[evaluation,measurement,contract,registered_epoch,approach_ref,free_ref,motion_ref,
                          evaluator_build,build['native_alignment'],replay_ref,ref(__file__),current_binding,entry_fresh],
        hardware_admission=False)
