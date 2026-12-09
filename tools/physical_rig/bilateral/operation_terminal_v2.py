"""Assess terminal evidence after the original finite owner has exited.

This code never stops a motor, retries recovery, or grants performance credit.
It closes the public operation only after actual ordinary restoration and
recorded child-process exit are independently confirmed.
"""
import json
import os
from pathlib import Path
import time

from current_operating_request import read, reference
from prepare_current_operation import put
from inspect_current_runtime import inspect
from operation_outcome import state_updates


def live(identity):
    path = Path('/proc') / str(identity['pid']) / 'stat'
    try:
        fields = path.read_text().rsplit(') ', 1)[1].split()
    except FileNotFoundError:
        return False
    ticks = identity.get('start_ticks')
    return ticks is None or str(ticks) == fields[19]


def owned_processes(root, inventory):
    retained = {(item['pid'], str(item['start_ticks'])) for item in inventory['processes']}
    records = {}
    paths = list(root.glob('*SPAWN*.json'))
    for directory in ('case01', 'positioning'):
        paths.extend((root / directory).rglob('*SPAWN*.json'))
    for path in paths:
        value = read(reference(path))
        item = value.get('identity', value)
        if item.get('pid'):
            records[(item['pid'], str(item.get('start_ticks')))] = dict(
                pid=item['pid'], start_ticks=item.get('start_ticks'), evidence=reference(path))
    for directory in ('case01', 'positioning'):
        for path in (root / directory).rglob('ROOT-TRIAL-RESULT.json'):
            for item in read(reference(path))['owned']:
                records[(item['pid'], str(item.get('start_ticks')))] = dict(
                    pid=item['pid'], start_ticks=item.get('start_ticks'), evidence=reference(path))
    for key, item in records.items():
        item['exited'] = not live(item)
        item['retained_ordinary_core'] = not item['exited'] and key in retained
        if not item['exited'] and not item['retained_ordinary_core']:
            raise ValueError('Recorded experimental child is still alive: ' + str(item['pid']))
    return list(records.values())


def main_stop_evidence(root, trial, marker):
    """Validate retained raw stop evidence; no claim of load at a manual STOP."""
    task = root / 'case01' / trial
    result_path = task / 'capture/result.json'
    if not result_path.exists():
        return dict(exercised=False, qualified=False)
    parent = read(reference(result_path))
    monitor = read(reference(task / 'capture/monitor-result.json'))
    owner = read(reference(task / 'task/ROOT-TRIAL-RESULT.json'))
    configuration = read(reference(task / 'task/TASK-CONFIG.json'))
    contract = read(configuration['execution_contract'])
    parent_config = reference(task / 'task/PARENT-CONFIG.json')
    selected = read(parent_config)
    if (configuration['trial_id'] != trial or contract['active_trial'] != trial
            or contract['sequence_plan'] != reference(root / 'SEQUENCE.json')
            or owner['task_configuration'] != reference(task / 'task/TASK-CONFIG.json')
            or owner['runtime_profile'] != configuration['runtime_profile']
            or parent['config_sha256'] != parent_config['sha256']
            or parent['controller_source'] != selected['controller_source']
            or parent['c_source'] != selected['c_source']):
        raise ValueError('Terminal artifacts belong to another task or selected source')
    if (not owner['parent_exited'] or owner['parent_timed_out'] or owner['forced']
            or not parent['parent_stop_confirmed']
            or not parent['lease_retirement']['success'] or not monitor['lease_retirement']['success']):
        return dict(exercised=True, qualified=False, reason='Original owner or stop/retirement failed')
    proofs = [('parent', parent['parent_disabled_proof']), ('monitor', monitor['disabled_proof'])]
    needed, found = {}, {}
    for role, proof in proofs:
        if proof['failure'] is not None or proof['duration'] < 2. or len(proof['axes']) != 3:
            return dict(exercised=True, qualified=False, reason='Original full disabled tail failed')
        for axis, value in proof['axes'].items():
            needed[(role, axis, 'TX')] = (value['fd'], 'fffffffffffffffd')
            raw = value['matched']['raw']
            needed[(role, axis, 'RX')] = (raw['receive_time'], raw['data_hex'])
    wire = task / 'capture/data/wire.jsonl'
    with wire.open() as stream:
        for line in stream:
            row = json.loads(line)
            stamp = row['received_steady'] / 1e9
            for key, (expected, data) in needed.items():
                if (row['kind'] == key[2] and row['data_hex'] == data
                        and abs(stamp - expected) < 1e-7
                        and (key[2] != 'TX' or row['can_id'] == int(key[1]))):
                    found[key] = row
    complete = len(found) == 12
    cancellation = owner['operator_cancellation']
    timing = None
    if marker is not None and cancellation['request_seen'] and cancellation['signal_sent']:
        timing = complete and all(0 <= value[0] - marker <= .040 for value in needed.values())
    return dict(exercised=True, qualified=complete, marker_timing_qualified=timing,
                original_parent=reference(result_path), original_monitor=reference(task / 'capture/monitor-result.json'),
                original_owner=reference(task / 'task/ROOT-TRIAL-RESULT.json'), wire=reference(wire),
                raw_matches=len(found), original_cleanup_errors=parent['cleanup_errors'],
                original_parent_failure=parent['failure'], original_monitor_failure=monitor['failure'],
                scope='Original terminal raw STOP and disabled tails; no loaded-state, normal-cycle or repeatability credit')


def finish(state_path, session_reference):
    before = reference(state_path)
    state = read(before)
    session = read(session_reference)
    root = Path(session['phase_directory'])
    result_path = root / 'OPERATION-RESULT.json'
    if (state.get('current_operator_session') != session_reference
            or state['active_phase'] != str(root)):
        raise ValueError('Terminal evidence belongs to another registered operation')
    if result_path.exists():
        result = reference(result_path)
        if not state['work_in_progress'] and state.get('current_operation_result') == result:
            return result
        raise ValueError('Existing result has not been committed; do not overwrite it')
    if not state['work_in_progress']:
        raise ValueError('Registered operation is already closed')
    sequence = read(session['sequence'])
    spec = read(sequence['sequence_spec'])
    child_path = root / 'PUBLIC-OPERATION-CHILD.json'
    if child_path.exists():
        child = read(reference(child_path))
        if (not child['child_exit_confirmed'] or live(child['identity'])
                or child['session'] != session_reference):
            raise ValueError('Original public start child has not exited')
        returncode = child['returncode']
    else:
        spawn_failure = root / 'PUBLIC-OPERATION-SPAWN-FAILURE.json'
        failed_spawn = False
        if spawn_failure.exists():
            failure = read(reference(spawn_failure))
            failed_spawn = (failure['session'] == session_reference
                            and failure['process_created'] is False
                            and not (root / 'PUBLIC-OPERATION-SPAWN.json').exists())
        prestart_cancel = (root / 'STOP').exists() and not (root / 'PUBLIC-OPERATION-START.json').exists()
        if (not (failed_spawn or prestart_cancel)
                or state['current_binding'] != spec['initial_binding']
                or state['physical_parent_invocations'] != spec['initial_physical_invocations']
                or state['candidate_physical_attempts'] != spec['initial_candidate_attempts']):
            raise ValueError('No exited child or untouched pre-start cancellation proof')
        returncode = None
    if not state['normal_restoration_complete'] or not state['all_axes_disabled']:
        raise ValueError('Original restoration is not complete')
    view = dict(state, work_in_progress=False)
    attempts = root / 'terminal-inspections'
    attempts.mkdir(exist_ok=True)
    attempt = attempts / ('%06d' % (len(list(attempts.iterdir())) + 1))
    attempt.mkdir()
    view_path = attempt / 'RESTORATION-VIEW.json'
    put(view_path, view)
    inventory = inspect(view_path)
    processes = owned_processes(root, inventory)
    inventory_ref = put(root / 'OPERATION-FINAL-RUNTIME.json', inventory)
    marker = read(reference(root / 'STOP'))['at'] if (root / 'STOP').exists() else None
    stop = main_stop_evidence(root, spec['request']['trial'], marker)
    normal = False
    remaining = root / 'REMAINING-RESULT.json'
    if returncode == 0 and remaining.exists():
        value = read(reference(remaining))
        if value['sequence'] != session['sequence']:
            raise ValueError('Normal result belongs to another sequence')
        normal = value['passed'] is True and len(value['completed_cases']) == 1
        normal = normal and all(read(item)['passed'] is True for item in value['completed_cases'])
        normal = normal and stop['qualified'] and not stop.get('original_cleanup_errors')
    outcome = 'completed' if normal else 'cancelled' if marker is not None else 'failed'
    if stop.get('marker_timing_qualified') is False:
        outcome = 'failed'
        normal = False
    physical = state['physical_parent_invocations'] - spec['initial_physical_invocations']
    main = state['candidate_physical_attempts'] - spec['initial_candidate_attempts']
    if not 0 <= main <= 1 or not 0 <= physical <= spec['resource_caps']['physical']:
        raise ValueError('Actual operation counters exceed the frozen reservation')
    result = put(result_path, dict(
        at=time.monotonic(), outcome=outcome, operation_completed=normal,
        session=session_reference, child=reference(child_path) if child_path.exists() else None,
        returncode=returncode, normal_sequence=reference(remaining) if remaining.exists() else None,
        stop_requested=marker is not None, main_stop_evidence=stop,
        restoration_confirmed=True, all_axes_disabled=True, final_runtime=inventory_ref,
        recorded_processes=processes, physical_calls=physical, main_calls=main,
        normal_cycle_acceptance_credit=0, matrix_credit=0, full_usability_qualified=False,
        automatic_retry=False, goal_complete=False))
    closed = put(root / 'CLOSED.json', dict(closed=True, passed=normal,
        outcome=outcome, result=result, restoration_confirmed=True, all_axes_disabled=True,
        automatic_retry=False, goal_complete=False))
    state.update(work_in_progress=False, current_phase_closed=closed,
                 current_operation_result=result, current_inventory=inventory_ref,
                 current_controller_actual_attempts=state['current_controller_actual_attempts'] + main,
                 current_operator_execution_entry_ready=False, updated_at=time.monotonic())
    reservations = [read(reference(path)) for path in (root / 'resource-reservations').glob('*.json')]
    for kind, key in [('B', 'next_B_trial'), ('AB', 'next_AB_trial')]:
        used = [int(item['trial'][len(kind):]) for item in reservations if item['kind'] == kind]
        if used:
            state[key] = max(state[key], max(used) + 1)
    state.update(state_updates(result, spec['request']['trial']))
    state['current_acceptance']['physical_attempts'] = state['candidate_physical_attempts']
    state['current_acceptance']['current_controller_actual_attempts'] = state['current_controller_actual_attempts']
    if reference(state_path) != before:
        raise ValueError('Authoritative state changed during terminal inspection')
    temporary = Path(state_path).with_name(Path(state_path).name + '.operation-close.tmp')
    with temporary.open('x') as stream:
        json.dump(state, stream, indent=2, ensure_ascii=False)
        stream.write('\n')
    os.replace(temporary, state_path)
    return result
