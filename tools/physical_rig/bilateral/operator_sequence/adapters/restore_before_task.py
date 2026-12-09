"""Ordinary disabled restoration if entry fails before any task exists.

This is a distinct no-start proof, not a fabricated stopped-task terminal.
The selected transition and independent finalizer remain unchanged.
"""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import sys

_cfg=json.loads(Path(os.environ['DM_UNLOADED_LIFECYCLE_CONFIG']).read_text())
_contract=json.loads(Path(_cfg['execution_contract']['path']).read_text())
T=Path(_contract['selected_tooling'])
sys.path.insert(0, str(T))
from build_unloaded_runtime import reference as ref
from prepare_unloaded_profile import put
from unloaded_runtime_context import read, checked
from run_unloaded_lifecycle import observe, exited
from preflight_unloaded_lifecycle import inspect


def verify_before_task(preparation):
    p = read(preparation)
    c = read(p['configuration'])
    profile = read(c['runtime_profile'])
    trial = Path(c['runtime_profile']['path']).parent.parent
    if (c['purpose'] != 'restoration' or profile['role'] not in ('active', 'passive')
            or Path(p['output']) != trial/'entry-abort-restoration'
            or c['task_plan'] != ref(trial/'profile/RESTORATION-TASK.json')
            or c['current_binding'] != ref(trial/'startup/completed/COMPLETED.json')):
        raise ValueError('Exact pre-task startup and restoration required')
    # No task means neither the IDLE controller nor a motion parent may have
    # been admitted. Once a task exists, use its existing abort/STOP route.
    if (trial/'task').exists() or (trial/'capture').exists():
        raise ValueError('A task/capture exists; exact task STOP proof is required')
    startup = read(ref(trial/'ACTUAL-STARTUP-RUN.json'))
    startup_preparation = ref(trial/'startup/PREPARATION.json')
    expected_command = ['/usr/bin/python3', '-B', str(T/'run_unloaded_lifecycle.py'),
        '--preparation', startup_preparation['path'], '--preparation-sha256', startup_preparation['sha256']]
    if (startup['returncode'] != 0 or not startup['child_exit_confirmed']
            or startup['command'] != expected_command
            or not exited(startup['child_identity'])):
        raise ValueError('Startup owner has not completed and exited')
    start_config = read(ref(trial/'startup/LIFECYCLE-CONFIG.json'))
    core = read(c['current_binding'])
    if (start_config['purpose'] != 'startup' or start_config['runtime_profile'] != c['runtime_profile']
            or read(startup_preparation)['configuration'] != ref(trial/'startup/LIFECYCLE-CONFIG.json')
            or c['current_wrapper'] != ref(start_config['paths']['wrapper'])
            or core['receipt'] != ref(start_config['paths']['receipt'])
            or core['C_plan'] != profile['plan']
            or not core['completed'] or not core['no_enable_requested']):
        raise ValueError('Startup did not establish this disabled core/profile')
    entry_owners = []
    for path in sorted((trial/'entry').glob('*-SPAWN.json')):
        record = read(ref(path))
        if not record['identity'].get('start_ticks') or not exited(record['identity']):
            raise ValueError('A paired entry owner remains live or has no identity')
        entry_owners.append(ref(path))
    return dict(passed=True, preparation=preparation, startup=ref(trial/'ACTUAL-STARTUP-RUN.json'),
        entry_owners=entry_owners, no_task=True, no_capture=True,
        task_STOP_claimed=False, hardware_admission=False)


def run(preparation):
    p = read(preparation)
    c = read(p['configuration'])
    if not c['hardware_admission'] or read(c['execution_contract']).get('hardware_admission') is not True:
        raise ValueError('Software preparation cannot restore a physical core')
    if read(c['runtime_profile'])['provenance'].get('software_fixture'):
        raise ValueError('Software profile cannot restore a physical core')
    if dict(os.environ) != read(p['environment']):
        raise ValueError('Exact restoration helper environment required')
    evidence = verify_before_task(preparation)
    root = Path(p['output'])
    checks = read(ref(Path(c['paths']['transition'])/'EXECUTION-CHECKS001.json'))
    if (checks.get('passed') is not True or checks.get('hardware_admission') is not True
            or checks['bindings'] != p['bindings'] or checks['plan'] != p['plan']
            or checks['transition_source'] != p['transition_source']):
        raise ValueError('Exact prepared restoration checks required')
    wrapper = Path(c['current_wrapper']['path'])
    sys.path.insert(0, str(wrapper.parent))
    spec = importlib.util.spec_from_file_location('pre_task_disabled_core', wrapper)
    observer = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(observer)
    if observer.D != read(c['current_binding']):
        raise ValueError('Pre-task current core changed')
    fresh = observer.fresh()
    for port in ('8081', '8082', '8088'):
        state = fresh['snapshot'][port]['state']
        if (state['phase'] != 0 or state['status'] != 0 or state['target_active']
                or state['active_source'] or state['task_active']):
            raise ValueError('Pre-task core is not disabled and unowned')
    evidence['fresh'] = put(root/'BEFORE-RESTORE-FRESH.json', fresh)
    put(root/'NO-TASK-PROOF.json', evidence)
    put(root/'OWNER-PREFLIGHT.json', inspect(preparation, after_stop=True))
    bundle = read(c['lifecycle_bundle'])
    for item in bundle['files']:
        checked(item)
    for key in ('transition_source', 'finalizer_source'):
        if p[key] not in bundle['files']:
            raise ValueError('Restoration executable is not selected')
    for path in (Path(c['paths']['receipt']), Path(c['paths']['binding']), Path(c['paths']['wrapper'])):
        if path.exists():
            raise ValueError('Restoration is single use')
    put(root/'OWNER-INTENT.json', dict(preparation=preparation,
        no_task_proof=ref(root/'NO-TASK-PROOF.json'), maximum_calls=1, automatic_retry=False))
    result = observe(['/usr/bin/python3', '-B', p['transition_source']['path']],
        read(p['environment']), root, 'transition', 200.)
    put(c['paths']['receipt'], result)
    if result['returncode']:
        raise RuntimeError('Pre-task ordinary restoration failed')
    outcome = read(ref(Path(c['paths']['transition'])/'RESULT.json'))
    if bool(outcome['success']) == bool(outcome['recovered']):
        raise ValueError('Transition has no unique verified final stage')
    result = observe(['/usr/bin/python3', '-B', p['finalizer_source']['path']],
        read(p['environment']), root, 'finalizer', 30.)
    put(root/'FINALIZER-RUN.json', result)
    if result['returncode']:
        raise RuntimeError('Independent pre-task restoration audit failed')
    return dict(passed=True, current_binding=ref(Path(c['paths']['binding'])/'COMPLETED.json'),
        current_wrapper=ref(c['paths']['wrapper']), source_or_controller_started=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--preparation', required=True)
    parser.add_argument('--preparation-sha256', required=True)
    args = parser.parse_args()
    print(json.dumps(run(dict(path=args.preparation, sha256=args.preparation_sha256))), flush=True)
