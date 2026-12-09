"""Classify an exact completed startup; rollback never admits a contact task.

This module reads evidence only. Live process/state checks remain mandatory in
sync_core before publishing any recovered ordinary core as current.
"""
from pathlib import Path
from workflow_common import read, ref, checked


class RecoveredStartup(RuntimeError):
    pass


def require_candidate(outcome):
    if outcome['kind'] == 'disabled_startup_rollback':
        raise RecoveredStartup('Candidate startup failed; original disabled core recovered: '
                               + outcome['original_candidate_error'])
    if outcome['kind'] != 'candidate_installed':
        raise ValueError('Unknown startup outcome')


def classify(trial, contract_reference):
    trial = Path(trial)
    contract = read(contract_reference)
    if trial != Path(contract['case_directory']) / contract['active_trial']:
        raise ValueError('Startup trial belongs to another contract')
    prep_ref = ref(trial/'startup/PREPARATION.json')
    prep = read(prep_ref)
    cfg_ref = ref(trial/'startup/LIFECYCLE-CONFIG.json')
    cfg = read(cfg_ref)
    profile_ref = ref(trial/'profile/PROFILE.json')
    profile = read(profile_ref)
    binding_ref = ref(trial/'startup/completed/COMPLETED.json')
    core = read(binding_ref)
    paths = cfg['paths']
    if (prep['configuration'] != cfg_ref or cfg['purpose'] != 'startup'
            or cfg['runtime_profile'] != profile_ref
            or cfg['execution_contract'] != contract_reference
            or Path(paths['binding']) != trial/'startup/completed'
            or Path(paths['transition']) != trial/'startup/transition'
            or Path(paths['receipt']) != trial/'startup/TRANSITION-RUN.json'
            or prep['environment'] != ref(trial/'startup/helper-environment.json')
            or core['receipt'] != ref(paths['receipt'])
            or core['transition'] != ref(trial/'startup/transition/RESULT.json')
            or core['raw_audit'] != ref(trial/'startup/completed/AUDIT.json')
            or core['recovery_binding'] != cfg['current_binding']):
        raise ValueError('Foreign startup evidence or predecessor')
    run_ref = ref(trial/'ACTUAL-STARTUP-RUN.json')
    run = read(run_ref)
    receipt = read(core['receipt'])
    finalizer = read(trial/'startup/FINALIZER-RUN.json')
    expected = ['/usr/bin/python3', '-B',
                str(Path(contract['selected_tooling'])/'run_unloaded_lifecycle.py'),
                '--preparation', prep_ref['path'], '--preparation-sha256', prep_ref['sha256']]
    if (run['command'] != expected
            or receipt['command'] != ['/usr/bin/python3', '-B', str(checked(prep['transition_source']))]
            or any(r['returncode'] != 0 or r['child_exit_confirmed'] is not True
                   or r.get('timeout') is not False for r in (run, receipt, finalizer))):
        raise ValueError('Exact successful lifecycle, transition and finalizer receipts required')
    outcome = read(core['transition'])
    audit = read(core['raw_audit'])
    if (core['completed'] is not True or core['no_enable_requested'] is not True
            or core['motion_admitted'] is not False
            or outcome['no_enable_requested'] is not True or outcome['motion_admitted'] is not False
            or outcome['violations'] or audit['passed'] is not True
            or audit['all_ABC_actual_disabled'] is not True
            or audit['observed_enable_frames'] != 0 or audit['observed_force_frames'] != 0):
        raise ValueError('Independently audited disabled no-force startup required')
    installed = core['candidate_installed'] is True and core['original_recovered'] is False
    recovered = core['candidate_installed'] is False and core['original_recovered'] is True
    expected_stage = 'candidate' if installed else 'recovery'
    if (not (installed or recovered) or outcome['success'] is not installed
            or outcome['recovered'] is not recovered
            or outcome['selected_final_stage'] != expected_stage
            or audit['selected_stage'] != expected_stage):
        raise ValueError('Conflicting or incomplete startup outcome')
    result = dict(passed=True, kind='candidate_installed' if installed else 'disabled_startup_rollback',
                  candidate_installed=installed, original_recovered=recovered,
                  current_binding=binding_ref, current_wrapper=ref(paths['wrapper']),
                  current_preparation=prep_ref, actual_startup_run=run_ref,
                  startup_outcome=core['transition'], independent_disabled_audit=core['raw_audit'],
                  ordinary_predecessor=cfg['current_binding'],
                  original_candidate_error=outcome.get('candidate_error'),
                  original_candidate_traceback=outcome.get('candidate_traceback'),
                  observed_enable_frames=0, observed_force_frames=0,
                  hardware_admission=False, additional_core_transitions=0, additional_physical_calls=0)
    if installed:
        if core['C_plan'] != profile['plan'] or outcome.get('candidate_error') is not None:
            raise ValueError('Candidate source plan differs or candidate reported an error')
        return result
    if not isinstance(outcome['candidate_error'], str) or not outcome['candidate_error']:
        raise ValueError('Preserve the original candidate failure')
    prior = read(cfg['current_binding'])
    entry_ref = ref(trial.parent/'ENTRY-STATUS.json')
    entry = read(entry_ref)
    if (any(entry.get(k) is not True for k in ('normal_restoration_complete',
              'current_ordinary_core_restored', 'all_axes_disabled'))
            or entry['current_binding'] != cfg['current_binding']
            or core['C_plan'] != prior['C_plan'] or core['C_reference'] != prior['C_reference']):
        raise ValueError('Original ordinary predecessor not restored')
    if ((trial/'task').exists() or (trial/'capture').exists()
            or list((trial/'entry').glob('*-SPAWN.json'))
            or (trial.parent/'COUNTED-MAIN-INTENT.json').exists()):
        raise ValueError('Rollback before task cannot replace an actual task STOP proof')
    plan = read(trial/'startup/transition/PLAN.json')
    if plan['current_binding'] != cfg['current_binding'] or plan['execution_contract'] != contract_reference:
        raise ValueError('Rollback transition plan differs')
    rows = {r['name']: r for r in plan['rows']}
    if set(rows) != {'broker', 'A', 'B', 'C'} or len(plan['rows']) != 4:
        raise ValueError('Exact four-role rollback plan required')
    for role, row in rows.items():
        records = [core['broker_record']] if role == 'broker' else core['selected_driver_records']
        matches = [r for r in records if r['identity'] == outcome['replacements'][role]]
        if len(matches) != 1:
            raise ValueError('Rollback role identity differs: '+role)
        record = matches[0]
        if (record['parameters'] != row['old_parameters']
                or core['core_environments'][str(record['identity']['pid'])] != row['rollback_environment']):
            raise ValueError('Original parameters/environment not restored: '+role)
        checked(record['parameters'])
        checked(row['rollback_environment'])
    retired = outcome['retired']
    if (not retired or any(r['exit_confirmed'] is not True for r in retired)
            or any(row['old_identity'] not in [r['identity'] for r in retired] for row in rows.values())):
        raise ValueError('Old process retirement not confirmed')
    result.update(entry_status=entry_ref, old_parameters_and_environments_restored=True,
                  no_task=True, no_capture=True, no_paired_entry_owner=True,
                  no_source_or_test_controller_started=True,
                  rollback_already_completed_by_original_owner=True,
                  ordinary_core_restored=True, all_axes_disabled=True)
    return result


def acknowledged_rollback(trial, contract_reference, state):
    """Cleanup can acknowledge only the exact independently synchronized rollback."""
    outcome = classify(trial, contract_reference)
    if outcome['kind'] != 'disabled_startup_rollback':
        return False
    review_ref = ref(Path(trial)/'STARTUP-ROLLBACK-REVIEW.json')
    review = read(review_ref)
    if (state.get('current_disabled_startup_rollback') != review_ref
            or state.get('current_restoration_kind') != 'disabled_startup_rollback'
            or any(state.get(k) is not True for k in ('normal_restoration_complete',
                'normal_restoration_verified', 'current_ordinary_core_restored', 'all_axes_disabled', 'source_free'))
            or any(state.get(k) != outcome[k] for k in ('current_binding', 'current_wrapper', 'current_preparation'))
            or any(review.get(k) != v for k, v in outcome.items())
            or review.get('retired_processes_exited') is not True
            or review.get('live_core_verified') is not True):
        raise ValueError('Recovered startup has not been independently synchronized')
    return True
