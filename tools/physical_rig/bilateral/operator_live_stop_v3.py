"""One prepared negative loaded STOP experiment through the public entry.

Run only with an exact prospectively registered live-observation requirement.
The original task owns motion limits, STOP evidence, retirement and recovery.
This program reads state and calls the public STOP command once; no retry.
"""
import argparse
import json
from pathlib import Path
import subprocess
import time

from current_operating_request import STATUS, checked, read, reference
from current_operating_session import selected_session
from operator_cancellation_scope import cancellation_directory
import operator_loaded_trigger as observation
import operator_observation_cadence as cadence


def write_new(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write('\n')
    return reference(path)


def select_task(session, requirement):
    root = Path(session['phase_directory'])
    trial = requirement['trial']
    if requirement['case_index'] != 1 or not trial.startswith('AB') or not trial[2:].isdigit():
        raise ValueError('One explicit main case is required')
    directory = root/'case01'/trial/'task'
    execution_ref = reference(directory/'EXECUTION.json')
    execution = read(execution_ref)
    task = read(execution['task_configuration'])
    contract = read(task['execution_contract'])
    family = read(session['family_packages'])['families']['negative']
    profile = read(task['runtime_profile'])
    parent = read(execution['parent_config'])
    if (execution['task_configuration'] != reference(directory/'TASK-CONFIG.json')
            or execution['parent_config'] != reference(directory/'PARENT-CONFIG.json')
            or task['task_directory'] != str(directory)
            or task['role'] != 'active' or task['hardware_admission'] is not True
            or task['trial_id'] != trial or contract['active_trial'] != trial
            or contract['family'] != 'negative'
            or contract['sequence_plan'] != session['sequence']
            or cancellation_directory(contract) != root
            or task['owner_bundle'] != family['selected_owner']
            or task['runtime_build'] != family['selected_runtime']
            or profile['task_id'] != trial
            or profile['controller'] != session['controller']
            or profile['parameter_reference'] != contract['active_parameters']
            or contract['active_parameters'] != requirement['parameters']
            or parent['output_directory'] != str(directory.parent/'capture')
            or parent['hardware_admission'] is not True):
        raise ValueError('Live observer must bind the actual selected task and sources')
    parameters = read(profile['parameter_reference'])
    if parameters['stiffness'] != 200. or parameters['local_damping'] != .8 or parameters['coupling_damping'] != .35:
        raise ValueError('This qualification is scoped to the declared K200 negative case')
    selection = dict(controller_source=parent['controller_source'], c_source=parent['c_source'],
                     lower_surface=parameters['known_free_lower_surface'],
                     contact_clearance=parameters['known_free_lower_contact_clearance'])
    return dict(execution=execution_ref, task=execution['task_configuration'],
                contract=task['execution_contract'], profile=task['runtime_profile'],
                parent=execution['parent_config'], selection=selection)


def run(state_path):
    _, _, session_ref, session = selected_session(state_path)
    root = Path(session['phase_directory'])
    requirement_ref = reference(root/'OPERATOR-STOP-REQUIREMENT.json')
    requirement = read(requirement_ref)
    sequence = read(session['sequence'])
    if (requirement['kind'] != 'live_negative_loaded_operator_stop_v3'
            or requirement['runner'] != reference(__file__)
            or requirement['entry'] != session['entry']
            or requirement['observer'] != reference(observation.__file__)
            or requirement['cadence'] != reference(cadence.__file__)
            or requirement['automatic_retry'] is not False
            or sequence['prospective_main_trials'] != [requirement['trial']]
            or (root/'STOP').exists() or (root/'OUTER-OWNER-INTENT.json').exists()):
        raise ValueError('An unused exact prospective live STOP experiment is required')
    checked(session['entry'])
    command = ['/usr/bin/python3', '-B', session['entry']['path'], 'start', '--state', str(state_path)]
    write_new(root/'LIVE-OPERATOR-INTENT.json', dict(at=time.monotonic(), session=session_ref,
              requirement=requirement_ref, command=command, maximum_start_calls=1, maximum_stop_calls=1))
    binding, stop_receipt, last_sample, last_result = None, None, None, None
    observations, errors, reads = [], [], 0
    witness = observation.LoadedTrigger()
    with (root/'LIVE-PUBLIC-START.stdout').open('x') as stdout, (root/'LIVE-PUBLIC-START.stderr').open('x') as stderr:
        child = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=stdout, stderr=stderr)
        write_new(root/'LIVE-PUBLIC-START-SPAWN.json', dict(pid=child.pid, at=time.monotonic(), command=command))
        while child.poll() is None and time.monotonic() < sequence['phase_deadline']:
            task = root/'case01'/requirement['trial']/'task'
            if stop_receipt is None and not (root/'STOP').exists() and (task/'PHYSICAL-INTENT.json').exists():
                if binding is None:
                    # The complete immutable task already exists before the
                    # original parent is launched. No log/START file is read.
                    binding = select_task(session, requirement)
                if reads < 2000:
                    try:
                        last_sample = observation.snapshot()
                        reads += 1
                        last_result = witness.observe(last_sample, **binding['selection'])
                        if len(observations) < 2000:
                            observations.append(last_result)
                    except (OSError, ValueError, KeyError) as error:
                        reads += 1
                        pass  # Each observation stands alone; no historical dwell to clear.
                        if len(errors) < 50:
                            errors.append(dict(at=time.monotonic(), error=repr(error)))
                        last_result = None
                    if last_result and last_result['ready']:
                        before = time.monotonic()
                        stop_command = ['/usr/bin/python3', '-B', session['entry']['path'], 'stop', '--state', str(state_path)]
                        stopped = subprocess.run(stop_command, capture_output=True, text=True, timeout=10)
                        # Submit STOP before diagnostic file output.
                        stop_receipt = write_new(root/'LIVE-PUBLIC-STOP-RECEIPT.json', dict(
                            before=before, after=time.monotonic(), command=stop_command,
                            returncode=stopped.returncode, stdout=stopped.stdout, stderr=stopped.stderr,
                            binding=binding, last_sample=last_sample, witness=last_result,
                            qualification_pending_raw_audit=True))
            time.sleep(cadence.interval(last_result) if stop_receipt is None else .020)
        if child.poll() is None:
            write_new(root/'LIVE-OWNER-OBSERVATION-EXPIRED.json', dict(at=time.monotonic(), pid=child.pid,
                      cleanup_owner='Original finite task and sequence; no signal sent to cleanup owners'))
            raise RuntimeError('Original phase deadline expired with owner still alive')
        returncode = child.wait()
    return write_new(root/'LIVE-OPERATOR-RUN.json', dict(at=time.monotonic(), child_pid=child.pid,
                     returncode=returncode, child_exit_confirmed=True, binding=binding,
                     stop_receipt=stop_receipt, snapshot_calls=reads, maximum_HTTP_GETs=3*reads,
                     observations=observations, observation_errors=errors,
                     physical_STOP_qualified=False, automatic_retry=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--state', type=Path, default=STATUS)
    args = parser.parse_args()
    print(json.dumps(run(args.state)))
