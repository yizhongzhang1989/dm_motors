#!/usr/bin/env python3
"""Check or execute exactly one prepared bilateral operating task.

This consumes an immutable prepared task. It never tunes an enabled controller,
creates a source, skips entry validation, or retries a failed physical task.
The selected counted runner retains independent STOP and ordinary restoration.
"""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import sys
import time

import operating_admission as policy


def request_binding(contract):
    package = policy.read(contract['selected_loaded_package'])
    request = contract['operating_parameters']
    if package.get('operating_request') != request:
        raise ValueError('Package and execution must select the same operating request')
    values = policy.profile_parameters(dict(
        profile_id='positive_p82_load60_direct_held26_v1', role='active',
        task_id=contract['active_trial'], controller=contract['controller'],
        parameter_reference=contract['active_parameters'],
        provenance=dict(operating_parameters=request)))
    if values is None:
        raise ValueError('Prepared task is missing its operating request')
    return values


def check(contract_reference):
    contract = policy.read(contract_reference)
    values = request_binding(contract)  # Reject bad knobs before importing executors.
    phase = Path(contract_reference['path']).parent
    if (Path(contract['closed_marker']) != phase/'CLOSED.json'
            or contract.get('hardware_admission') is not True
            or contract.get('software_fixture') is not False
            or contract.get('automatic_retry') is not False
            or contract.get('maximum_physical_calls') != 1
            or contract.get('maximum_AB_calls') != 1
            or contract.get('maximum_B_calls') != 0
            or (phase/'CLOSED.json').exists()
            or time.monotonic() >= contract['preparation_deadline']
            or time.monotonic()+600 >= contract['phase_deadline']):
        raise ValueError('One unexpired prepared physical task with cleanup reserve required')
    selected = {item['path']:item for item in contract['source_refs']}
    for item in selected.values():
        policy.checked(item)
    prefix = policy.read(policy.reference(phase/'MAIN-FULL-ROOT-PREFIX-REVIEW.json'))
    if (prefix.get('passed') is not True
            or prefix.get('execution_contract') != contract_reference
            or prefix.get('before_counted_GO') is not True
            or prefix.get('live_reads') != 0
            or prefix.get('ROS_initialized') is not False
            or selected.get(prefix['worker']['path']) != prefix['worker']):
        raise ValueError('Selected main owner prefix must pass before counted execution')
    adapter = phase/'pair_admission.py'
    runner = phase/'run_counted_pair.py'
    if (selected.get(str(adapter)) != policy.reference(adapter)
            or selected.get(str(runner)) != policy.reference(runner)
            or selected.get(str(Path(__file__).resolve())) != policy.reference(__file__)):
        raise ValueError('Execution front door and counted adapter must be pinned before use')
    package = policy.read(contract['selected_loaded_package'])
    sys.path[:0] = [str(phase), package['selected_tooling']]
    spec = importlib.util.spec_from_file_location('selected_operating_adapter',adapter)
    module = importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    actual = module.validate_actual(contract,'active')
    state = policy.read(policy.reference(module.SP))
    if (not state['work_in_progress'] or state['active_phase'] != str(phase)
            or state['current_binding'] != actual['actual_core']
            or state['physical_parent_invocations'] != actual['ordinal']-1
            or (phase/'COUNTED-ACTIVE-INTENT.json').exists()):
        raise ValueError('Current state must match this unused prepared task')
    return dict(passed=True,contract=contract_reference,actual=actual,
                settings={k:values[k] for k in ('stiffness','local_damping','coupling_damping')},
                runner=policy.reference(runner),physical_calls=0,
                hardware_execution_started=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--contract',type=Path,required=True)
    parser.add_argument('--sha256',required=True)
    parser.add_argument('--execute',action='store_true')
    args=parser.parse_args()
    result=check(dict(path=str(args.contract.resolve()),sha256=args.sha256))
    print(json.dumps(result,allow_nan=False),flush=True)
    if args.execute:
        # This process is replaced; the exact runner counts once and owns STOP
        # and restoration. No second invocation is attempted here.
        command=['/usr/bin/python3','-B',result['runner']['path'],'active']
        os.execv(command[0],command)


if __name__=='__main__':
    main()
