#!/usr/bin/env python3
"""Check, start, cancel or inspect one current prepared operating session.

Preparation must register its exact frozen sequence in the current rig status.
Start preserves the selected single-use runner. STOP latches cancellation for
the reviewed task owners; its reply is not a motor-disable confirmation.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

from current_operating_request import STATUS, checked, read, reference
from operator_cancellation import latch


def selected_session(state_path):
    state_reference = reference(state_path)
    state = read(state_reference)
    session_reference = state['current_operator_session']
    session = read(session_reference)
    phase = Path(session['phase_directory'])
    if (type(session['schema']) is not int or session['schema'] != 1
            or not phase.is_absolute() or session['kind'] != 'prepared_operator_session_v1'
            or session['entry'] != reference(__file__)
            or session['controller'] != state['current_controller_candidate']
            or session['hardware_admission'] is not True
            or session['automatic_retry'] is not False
            or session['cancellation_owners_selected'] is not True
            or not state['work_in_progress'] or state['active_phase'] != str(phase)
            or Path(session['sequence']['path']) != phase/'SEQUENCE.json'
            or Path(session['runner']['path']) != phase/'run_sequence.py'):
        raise ValueError('One exact current prepared operator session is required')
    return state_reference, state, session_reference, session


def check(state_path):
    state_reference, state, session_reference, session = selected_session(state_path)
    sequence = read(session['sequence'])
    package = read(sequence['execution_package'])
    pins = {item['path']:item for item in package['files']}
    if (pins.get(session['runner']['path']) != session['runner']
            or pins.get(session['entry']['path']) != session['entry']
            or session['execution_package'] != sequence['execution_package']
            or session['family_packages'] != sequence['family_packages']
            or session['cancellation_component']['sha256'] != reference(
                Path(__file__).with_name('operator_cancellation.py'))['sha256']
            or not state['all_axes_disabled'] or not state['normal_restoration_complete']):
        raise ValueError('Prepared session package, cancellation component or stopped state differs')
    checked(session['runner'])
    checked(session['cancellation_component'])
    registry_reference = session['positioning_registry']
    if (Path(registry_reference['path']) != Path(session['phase_directory'])/'POSITIONING-PACKAGES-v2.json'
            or pins.get(registry_reference['path']) != registry_reference):
        raise ValueError('Exact positioning registry must be pinned in this session')
    families = read(session['family_packages'])['families']
    owners = [family['selected_owner'] for family in families.values()]
    owners += [read(item['build'])['owner']
               for item in read(registry_reference)['entries'].values()]
    for owner_reference in owners:
        owner = read(owner_reference)
        component = owner.get('operator_cancellation_component')
        if (owner.get('operator_cancellation_candidate') is not True
                or not component or component['sha256'] != session['cancellation_component']['sha256']
                or component not in owner['files']):
            raise ValueError('Every selected main and positioning owner must carry the reviewed relay')
        checked(component)
    # A fresh interpreter avoids selecting another phase through sys.modules.
    # The actual selected driver performs the original count, clock, STOP,
    # manifest and full immutable-file checks. No execution body is called.
    code = """import importlib.util,json,sys
from pathlib import Path
p=Path(sys.argv[1]);sys.path[:0]=[str(p.parent),str(p.parent/'adapters')]
s=importlib.util.spec_from_file_location('actual_operator_sequence_selector',p)
m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
m.selected(dict(path=sys.argv[2],sha256=sys.argv[3]))
print(json.dumps(dict(passed=True,physical_calls=0)))
"""
    checked(sequence['sequence_driver'])
    result = subprocess.run(
        ['/usr/bin/python3','-B','-c',code,sequence['sequence_driver']['path'],
         session['sequence']['path'],session['sequence']['sha256']],
        env=read(sequence['initial_environment']), capture_output=True, text=True,
        timeout=120, check=True)
    if json.loads(result.stdout) != dict(passed=True, physical_calls=0):
        raise ValueError('Actual selected driver did not confirm preparation')
    if reference(state_path) != state_reference:
        raise ValueError('Current state changed during preparation check')
    return dict(passed=True, session=session_reference, runner=session['runner'],
                phase_directory=session['phase_directory'], physical_calls=0,
                hardware_execution_started=False,
                live_motion_admission='Original selected stages check fresh hardware before motion')


def start(state_path):
    result = check(state_path)
    print(json.dumps(result), flush=True)
    # The original runner owns exclusive intent, execution, STOP and restoration.
    # It rechecks current state and cancellation before its only launch.
    os.execv('/usr/bin/python3', ['/usr/bin/python3','-B',result['runner']['path']])


def stop(state_path):
    _, _, session_reference, session = selected_session(state_path)
    # Keep cancellation independent of slow full-package hashing or subprocess
    # discovery. Session registration binds the already reviewed owner relays.
    result = latch(session['phase_directory'])
    result.update(session=session_reference, phase_directory=session['phase_directory'],
                  next_operation_allowed=False,
                  confirmation='Original raw STOP and restoration receipts are still required')
    return result


def status(state_path):
    state = read(reference(state_path))
    if not state['work_in_progress']:
        from inspect_current_runtime import inspect
        actual = inspect(state_path)
        return dict(work_in_progress=False, actual_restored_runtime_verified=actual['passed'],
                    all_axes_disabled=True, full_usability_qualified=state['full_usability_qualified'])
    _, _, session_reference, session = selected_session(state_path)
    phase = Path(session['phase_directory'])
    return dict(work_in_progress=True, session=session_reference,
                stop_requested=(phase/'STOP').exists(),
                motors_disabled_confirmed=False, restoration_confirmed=False,
                active_trial=state.get('active_trial'),
                confirmation='Active progress is not a fresh motor-disable observation')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['check','start','stop','status'])
    parser.add_argument('--state', type=Path, default=STATUS)
    args = parser.parse_args()
    if args.action == 'start':
        start(args.state)
    else:
        result = {'check':check,'stop':stop,'status':status}[args.action](args.state)
        print(json.dumps(result, allow_nan=False))


if __name__ == '__main__':
    main()
