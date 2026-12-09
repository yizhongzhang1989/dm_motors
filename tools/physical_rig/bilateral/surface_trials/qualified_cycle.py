#!/usr/bin/env python3
"""Run one already-admitted physical bundle without replacing its safety programs.

Exit 0 means normal protocol, STOP and intended restoration completed. Performance
is assessed separately. Exit 3 means the same owned process still needs observation;
`observe` never starts a second trial or repeats an already started restoration.
"""
from __future__ import annotations

import argparse
import fcntl
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

SCHEMA = 'dm-qualified-cycle-v1'
SELF = Path(__file__).resolve()
_interrupt_requested = False

def request_interrupt(signum, frame):
    global _interrupt_requested
    _interrupt_requested = True

ROLES = ('root', 'transition', 'finalizer')
PIN_NAMES = ('entry', 'interpreter', 'admission', 'parent_config', 'parent_program',
             'core_binding', 'wrapper', 'environment', 'controller_spawn', 'budget',
             'root_program', 'transition_program', 'finalizer_program',
             'recovery_plan', 'recovery_checks', 'recovery_bindings', 'recovery_environment')
ARTIFACT_NAMES = ('root_launch', 'trial_intent', 'parent_spawn', 'root_result',
                  'outer_stop', 'controller_retired', 'protocol_result',
                  'restore_spawn', 'restore_receipt', 'restore_result',
                  'finalizer_run', 'restored_binding')


class Refusal(RuntimeError):
    pass


def require(condition, message):
    if not condition:
        raise Refusal(message)


def read(path):
    return json.loads(Path(path).read_text())


def reference(path):
    p = Path(path).resolve()
    return {'path': str(p), 'sha256': hashlib.sha256(p.read_bytes()).hexdigest()}


def verify(ref):
    require(reference(ref['path']) == ref, 'Changed pinned file: ' + ref['path'])
    return Path(ref['path'])


def write_once(path, value):
    # Readers only use completed documents: publish atomically without replacing.
    p = Path(path)
    temporary = p.with_name(p.name + f'.{os.getpid()}.tmp')
    with temporary.open('x') as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write('\n')
        stream.flush()
        os.fsync(stream.fileno())
    try:
        os.link(temporary, p)
    finally:
        temporary.unlink()


def identity(pid):
    root = Path('/proc', str(pid))
    fields = (root / 'stat').read_text().rsplit(') ', 1)[1].split()
    return {'pid': pid, 'start_ticks': fields[19], 'state': fields[0]}


def alive(ident):
    try:
        now = identity(ident['pid'])
        return now['start_ticks'] == str(ident['start_ticks']) and now['state'] not in ('Z', 'X')
    except FileNotFoundError:
        return False


def command_matches(ident, command):
    if not alive(ident):
        return False
    try:
        actual = Path('/proc', str(ident['pid']), 'cmdline').read_bytes().split(b'\0')[:-1]
        return bool(actual) and Path(os.fsdecode(actual[0])).resolve() == Path(command[0]).resolve() and actual[1:] == [os.fsencode(x) for x in command[1:]] and alive(ident)
    except FileNotFoundError:
        return False


def boot_id():
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def load_bundle(path):
    b = read(path)
    require(b['schema'] == SCHEMA, 'Unsupported bundle schema')
    require(set(b['pins']) == set(PIN_NAMES), 'Incomplete bundle pins')
    require(set(b['artifacts']) == set(ARTIFACT_NAMES), 'Incomplete artifact paths')
    for value in [b['run_directory'], *b['artifacts'].values()]:
        require(Path(value).is_absolute(), 'Artifact paths must be absolute')
    require(len(set(b['artifacts'].values())) == len(ARTIFACT_NAMES), 'Aliased artifact paths')
    require(type(b['execution_authorized']) is bool, 'Explicit execution scope required')
    for role, ceiling in [('root', 110.), ('transition', 110.), ('finalizer', 30.)]:
        v = b['observation_seconds'][role]
        require(type(v) in (int, float) and math.isfinite(v) and 0 < v <= ceiling,
                'Invalid observation duration')
    return b


def verify_bundle(b):
    for ref in b['pins'].values():
        verify(ref)
    require(b['pins']['entry'] == reference(SELF), 'Entry version changed')
    admission = read(b['pins']['admission']['path'])
    require(admission['passed'] is True and admission['maximum_contact_invocations'] == 1
            and admission['automatic_retry'] is False, 'Single-use admission required')
    for ref in admission['ingress_files']:
        verify(ref)
    admitted = {(r['path'], r['sha256']) for r in admission['ingress_files']}
    for key in ('root_program', 'parent_program', 'transition_program', 'finalizer_program'):
        pin = b['pins'][key]
        require((pin['path'], pin['sha256']) in admitted, 'Program is outside the actual admission: ' + key)
    require(admission['parent'] == b['pins']['parent_config']
            and admission['recovery'] == b['pins']['recovery_checks'], 'Parent/recovery admission mismatch')
    config = read(b['pins']['parent_config']['path'])
    require(config['runner_source'] == b['pins']['parent_program'], 'Parent program mismatch')
    core = read(b['pins']['core_binding']['path'])
    require(core['epoch'] == b['expected_epoch'], 'Core epoch mismatch')
    plan = read(b['pins']['recovery_plan']['path'])
    require(plan['current_binding'] == b['pins']['core_binding']
            and plan['task_plan'] == b['pins']['parent_config'], 'Restoration belongs to another task')
    checks = read(b['pins']['recovery_checks']['path'])
    bindings = read(b['pins']['recovery_bindings']['path'])
    require(checks['passed'] is True and checks['plan'] == b['pins']['recovery_plan']
            and checks['bindings'] == b['pins']['recovery_bindings']
            and checks['transition_source'] == b['pins']['transition_program'], 'Recovery qualification mismatch')
    require(bindings['plan'] == b['pins']['recovery_plan']
            and bindings['current_wrapper'] == b['pins']['wrapper']
            and bindings['helper_environment'] == b['pins']['recovery_environment'], 'Recovery bindings mismatch')
    for ref in bindings['source_pins']:
        verify(ref)
    return admission


def consumed(b):
    keys = ('root_launch', 'trial_intent', 'root_result', 'restore_spawn',
            'restore_receipt', 'restore_result', 'finalizer_run', 'restored_binding')
    return [b['artifacts'][key] for key in keys if Path(b['artifacts'][key]).exists()]


def fresh_ready(b):
    """Runs only in a short-lived child; the pinned wrapper verifies live core identities."""
    verify_bundle(b)
    wrapper = Path(b['pins']['wrapper']['path'])
    sys.path.insert(0, str(wrapper.parent))
    spec = importlib.util.spec_from_file_location('qualified_current_wrapper', wrapper)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    require(module.D == read(b['pins']['core_binding']['path']), 'Wrapper/core binding differs')
    fresh = module.fresh()
    for port in ('8081', '8082', '8088'):
        state = fresh['snapshot'][port]['state']
        require(state['phase'] == state['status'] == 0 and not state['target_active']
                and not state['active_source'] and state['feedback_fresh']
                and state['absolute_position_valid'] and 0 <= state['feedback_age'] < .020,
                'Fresh disabled entry required: ' + port)
    controller = read(b['pins']['controller_spawn']['path'])['identity']
    require(command_matches(controller, controller['args']), 'Prepared controller identity changed')
    require(hashlib.sha256(Path(controller['program']).read_bytes()).hexdigest()
            == controller['program_sha256'], 'Controller executable changed')
    return {'passed': True, 'at': time.monotonic(), 'epoch': module.D['epoch'],
            'controller': controller, 'all_axes_disabled': True}


def root_terminal_proof(b):
    """Keep the old restoration prerequisites and also check actual owned processes."""
    a = b['artifacts']
    root = read(a['root_result'])
    stop = read(a['outer_stop'])
    retired = read(a['controller_retired'])
    require(root['parent_exited'] is True and stop['passed'] is True and retired['exited'] is True,
            'Original STOP/retirement prerequisites are incomplete')
    controller = read(b['pins']['controller_spawn']['path'])['identity']
    require(retired['identity'] == controller and not alive(controller), 'Controller still live or identity differs')
    for owned in root['owned']:
        require(owned['exited'] is True and not alive(owned), 'Owned task process remains live')
    require(not alive(read(a['root_launch'])['identity']), 'Root process remains live')
    bindings = read(b['pins']['recovery_bindings']['path'])
    verify(bindings['current_manifest'])
    return root


def role_command(b, role):
    return [b['pins']['interpreter']['path'], '-B', b['pins'][role + '_program']['path']]


def parent_command(b):
    return [b['pins']['interpreter']['path'], '-B', b['pins']['parent_program']['path'],
            '--config', b['pins']['parent_config']['path'], '--execute']


def relay_stop(b):
    """Signal the original parent's installed STOP handler, never the outer cleanup."""
    directory = Path(b['run_directory'])
    request = directory / 'STOP-REQUEST.json'
    delivery = directory / 'STOP-DELIVERY-CLAIM.json'
    parent = Path(b['artifacts']['parent_spawn'])
    if not request.exists() or delivery.exists() or not parent.exists():
        return
    ident = read(parent)
    if not command_matches(ident, parent_command(b)):
        return
    # pidfd binds the signal to the checked process even if the numeric PID is reused.
    fd = os.pidfd_open(ident['pid'])
    try:
        require(command_matches(ident, parent_command(b)), 'Parent identity changed before STOP')
        try:
            write_once(delivery, {'at': time.monotonic(), 'identity': ident, 'signal': 'SIGINT'})
        except FileExistsError:
            return
        signal.pidfd_send_signal(fd, signal.SIGINT)
        write_once(directory / 'STOP-DELIVERY.json', {'at': time.monotonic(), 'identity': ident, 'signal': 'SIGINT', 'sent': True})
    finally:
        os.close(fd)


def phase_gate(b, role, directory):
    verify_bundle(b)
    claim = read(directory / 'CLAIM.json')
    require(claim['bundle'] == reference(claim['bundle']['path']) and read(claim['bundle']['path']) == b, 'Claim bundle changed')
    if role == 'root':
        require(not consumed(b), 'Task bundle was already consumed')
        ready = read(directory / 'READY.json')
        require(ready['passed'] is True and ready['epoch'] == b['expected_epoch']
                and 0 <= time.monotonic() - ready['at'] < 10., 'Entry observation expired')
        require(not (directory / 'STOP-REQUEST.json').exists(), 'STOP requested before launch')
    elif role == 'transition':
        root_terminal_proof(b)
        for key in ('restore_spawn', 'restore_receipt', 'restore_result', 'finalizer_run', 'restored_binding'):
            require(not Path(b['artifacts'][key]).exists(), 'Recovery was already started')
    else:
        transition = read(directory / 'transition-EXIT.json')
        result = read(b['artifacts']['restore_result'])
        require(transition['returncode'] == 0 and not alive(transition['identity']), 'Transition is not terminal-successful')
        require(bool(result['success']) != bool(result['recovered']), 'Ambiguous restoration result')
        require(not Path(b['artifacts']['finalizer_run']).exists()
                and not Path(b['artifacts']['restored_binding']).exists(), 'Finalizer already consumed')


def child_worker(bundle_path, role):
    b = load_bundle(bundle_path)
    directory = Path(b['run_directory'])
    require((directory / f'{role}-STARTED.json').exists(), 'Missing phase claim')
    try:
        write_once(directory / f'{role}-WORKING.json', {'identity': identity(os.getpid())})
    except FileExistsError:
        return 2
    started = time.monotonic()
    process = None
    try:
        phase_gate(b, role, directory)
        env_pin = 'environment' if role == 'root' else 'recovery_environment'
        environment = read(b['pins'][env_pin]['path'])
        command = role_command(b, role)
        with (directory / f'{role}.stdout').open('x') as out, (directory / f'{role}.stderr').open('x') as err:
            process = subprocess.Popen(command, env=environment, stdin=subprocess.DEVNULL,
                                       stdout=out, stderr=err, start_new_session=True)
            ident = identity(process.pid)
            launch = {'at': started, 'identity': ident, 'command': command}
            write_once(directory / f'{role}-LAUNCH.json', launch)
            if role in ('root', 'transition'):
                key = 'root_launch' if role == 'root' else 'restore_spawn'
                write_once(b['artifacts'][key], launch)
            while process.poll() is None:
                if role == 'root':
                    try:
                        relay_stop(b)
                    except (OSError, Refusal) as error:
                        failure = directory / 'STOP-DELIVERY-ERROR.json'
                        if not failure.exists():write_once(failure, {'error': repr(error), 'at': time.monotonic()})
                try:
                    process.wait(timeout=.1)
                except subprocess.TimeoutExpired:
                    pass
            code = process.wait()
        exit_record = {'at': time.monotonic(), 'started': started, 'identity': ident,
                       'command': command, 'returncode': code, 'child_exit_confirmed': True,
                       'stdout': reference(directory / f'{role}.stdout'),
                       'stderr': reference(directory / f'{role}.stderr')}
        if role == 'transition':
            receipt = dict(exit_record, child_pid=process.pid, timeout=False)
            write_once(b['artifacts']['restore_receipt'], receipt)
        if role == 'finalizer':
            write_once(b['artifacts']['finalizer_run'], dict(command=command, returncode=code,
                       stdout=(directory / f'{role}.stdout').read_text(),
                       stderr=(directory / f'{role}.stderr').read_text()))
        write_once(directory / f'{role}-EXIT.json', exit_record)
        return code
    except BaseException as error:
        # Never relaunch an unknown or still-live child to compensate for an observer error.
        write_once(directory / f'{role}-ERROR.json', {'at': time.monotonic(), 'error': repr(error),
                   'child': identity(process.pid) if process is not None and process.poll() is None else None})
        return 2


def launch_phase(bundle_path, b, role):
    directory = Path(b['run_directory'])
    write_once(directory / f'{role}-STARTED.json', {'at': time.monotonic(), 'role': role})
    command = [b['pins']['interpreter']['path'], '-B', str(SELF), '_child', str(bundle_path), role]
    with (directory / f'{role}-worker.stdout').open('x') as out, (directory / f'{role}-worker.stderr').open('x') as err:
        worker = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=out, stderr=err,
                                  start_new_session=True)
    write_once(directory / f'{role}-WORKER.json', {'identity': identity(worker.pid), 'command': command})
    return worker


def wait_phase(b, role, worker=None):
    global _interrupt_requested
    directory = Path(b['run_directory'])
    end = time.monotonic() + b['observation_seconds'][role]
    while True:
        if _interrupt_requested:
            _interrupt_requested = False
            stop(b)  # Queue to the original parent; never interrupt restoration.
        if worker is not None:
            worker.poll()  # Reap our worker when this process owns it.
        if (directory / f'{role}-EXIT.json').exists():
            return 'terminal'
        error = directory / f'{role}-ERROR.json'
        if error.exists():
            e = read(error)
            return 'live' if e.get('child') and alive(e['child']) else 'error'
        if time.monotonic() >= end:
            owner = directory / f'{role}-WORKER.json'
            require(owner.exists(), 'No worker identity: observation requires inspection')
            live = alive(read(owner)['identity'])
            launch = directory / f'{role}-LAUNCH.json'
            live = live or (launch.exists() and alive(read(launch)['identity']))
            if not live:
                return 'error'
            write_once(directory / f'{role}-WAIT-{time.monotonic_ns()}.json',
                       {'at': time.monotonic(), 'live_verified': True, 'no_restart': True})
            return 'live'
        time.sleep(.05)


def summarize(root, protocol, stop, transition, finalizer, *, root_returncode, performance=None):
    normal = bool(root and root_returncode == 0 and root.get('parent_returncode') == 0
                  and root.get('parent_exited') is True and not root.get('parent_timed_out')
                  and not root.get('problem') and not root.get('forced')
                  and root.get('execution_complete') is True and protocol
                  and protocol.get('execution_complete') is True and protocol.get('parent_stop_confirmed') is True
                  and not protocol.get('failure') and not protocol.get('cleanup_errors'))
    stop_passed = bool(stop and stop.get('passed') is True)
    finalized = bool(finalizer and finalizer.get('returncode') == 0)
    restored = bool(transition and transition.get('success') is True
                    and transition.get('recovered') is False and finalized)
    rollback = bool(transition and transition.get('recovered') is True and finalized)
    performance_passed = bool(performance and performance.get('full_usability_qualified') is True)
    lifecycle = normal and stop_passed and restored
    return {'normal_protocol_passed': normal, 'outer_stop_passed': stop_passed,
            'intended_restoration_passed': restored, 'rollback_completed': rollback,
            'performance_assessed': performance is not None, 'performance_passed': performance_passed,
            'lifecycle_passed': lifecycle, 'full_usability_qualified': lifecycle and performance_passed}


def optional(path):
    try:
        return read(path)
    except FileNotFoundError:
        return None


def outcome(b, error=None):
    a = b['artifacts']; directory = Path(b['run_directory'])
    errors = []
    def evidence(path):
        try:
            value = optional(path)
            if value is not None and not isinstance(value, dict):
                raise ValueError('Expected object')
            return value
        except (OSError, ValueError) as problem:
            errors.append({'path': str(path), 'error': str(problem)})
            return None
    root_exit = evidence(directory / 'root-EXIT.json') or {}
    result = summarize(evidence(a['root_result']), evidence(a['protocol_result']),
                       evidence(a['outer_stop']), evidence(a['restore_result']),
                       evidence(a['finalizer_run']), root_returncode=root_exit.get('returncode'))
    stop_error = evidence(directory / 'STOP-DELIVERY-ERROR.json')
    if stop_error:errors.append(stop_error)
    result['artifact_errors'] = errors
    result.update(at=time.monotonic(), root_returncode=root_exit.get('returncode'), error=error,
                  physical_performance_requires_separate_assessment=True)
    if error or errors:
        result['lifecycle_passed'] = result['full_usability_qualified'] = False
    return result


def drive(bundle_path, b, start=False):
    directory = Path(b['run_directory'])
    with (directory / 'observer.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise Refusal('Another observer owns this run; use status or stop')
        if (directory / 'RESULT.json').exists():
            r = read(directory / 'RESULT.json'); return (0 if r['lifecycle_passed'] else 1), r
        try:
            for role in ROLES:
                worker = None
                if not (directory / f'{role}-STARTED.json').exists():
                    require(role != 'root' or start, 'Observe cannot start a trial')
                    if role == 'transition':
                        root_terminal_proof(b)
                    elif role == 'finalizer':
                        phase_gate(b, role, directory)
                    worker = launch_phase(bundle_path, b, role)
                status = wait_phase(b, role, worker)
                if status == 'live':
                    return 3, {'state': 'observing', 'role': role, 'live_verified': True,
                               'same_run': str(directory), 'no_restart': True}
                if status != 'terminal':
                    require(role == 'root', 'Phase failed before a terminal receipt: ' + role)
                    root_terminal_proof(b)  # Unknown root exit remains failure, but guarded recovery can proceed.
                if role != 'root':
                    require(read(directory / f'{role}-EXIT.json')['returncode'] == 0,
                            'Restoration phase failed: ' + role)
            restored = read(b['artifacts']['restored_binding'])
            require(restored['completed'] is True and restored['no_enable_requested'] is True
                    and restored['motion_admitted'] is False and restored['epoch'] != b['expected_epoch'],
                    'Finalizer did not publish a completed disabled binding')
            result = outcome(b)
        except (Refusal, OSError, KeyError, ValueError) as error:
            result = outcome(b, repr(error))
        write_once(directory / 'RESULT.json', result)
        return (0 if result['lifecycle_passed'] else 1), result


def execute(bundle_path, b):
    verify_bundle(b)
    require(b['execution_authorized'], 'Historical/planning bundle cannot execute')
    require(b['boot_id'] == boot_id(), 'Bundle belongs to a different boot')
    require(not consumed(b), 'Bundle already consumed; no repeat execution')
    budget = read(b['pins']['budget']['path'])
    require(time.monotonic() + 150 < budget['hypothesis_deadline'], 'Original phase budget expired')
    directory = Path(b['run_directory'])
    directory.mkdir()  # One permanent claim; never clear it for a retry.
    write_once(directory / 'CLAIM.json', {'at': time.monotonic(), 'bundle': reference(bundle_path)})
    command = [b['pins']['interpreter']['path'], '-B', str(SELF), '_ready', str(bundle_path)]
    ready = subprocess.run(command, env=read(b['pins']['environment']['path']),
                           capture_output=True, text=True, timeout=10.)
    write_once(directory / 'READINESS-RUN.json', {'returncode': ready.returncode,
               'stdout': ready.stdout, 'stderr': ready.stderr})
    require(ready.returncode == 0, 'Live readiness refused; no trial started')
    write_once(directory / 'READY.json', json.loads(ready.stdout))
    return drive(bundle_path, b, start=True)


def status(b):
    directory = Path(b['run_directory'])
    if (directory / 'RESULT.json').exists():
        return read(directory / 'RESULT.json')
    roles = {}
    for role in ROLES:
        launched = optional(directory / f'{role}-LAUNCH.json')
        worker = optional(directory / f'{role}-WORKER.json')
        roles[role] = {'started': (directory / f'{role}-STARTED.json').exists(),
                       'child_live': bool(launched and alive(launched['identity'])),
                       'worker_live': bool(worker and alive(worker['identity'])),
                       'terminal_receipt': (directory / f'{role}-EXIT.json').exists()}
    return {'state': 'claimed' if (directory / 'CLAIM.json').exists() else 'not_started_by_this_entry',
            'consumed_artifacts': consumed(b), 'roles': roles, 'full_usability_qualified': False}


def stop(b):
    directory = Path(b['run_directory'])
    require((directory / 'CLAIM.json').exists(), 'No run owned by this entry')
    claim = read(directory / 'CLAIM.json'); require(read(claim['bundle']['path']) == b, 'Run bundle differs')
    if not (directory / 'STOP-REQUEST.json').exists():
        try:
            write_once(directory / 'STOP-REQUEST.json', {'at': time.monotonic()})
        except FileExistsError:
            pass
    if not (directory / 'transition-STARTED.json').exists():
        relay_stop(b)
    return {'stop_requested': True, 'delivery': optional(directory / 'STOP-DELIVERY.json'),
            'state': status(b), 'recovery_not_interrupted': True}


def bind(spec_path, output, archival=False):
    spec = read(spec_path)
    pins = {k: reference(v) for k, v in spec['pins'].items()}
    pins.update(entry=reference(SELF), interpreter=reference('/usr/bin/python3'))
    b = {'schema': SCHEMA, 'trial': spec['trial'], 'run_directory': str(Path(spec['run_directory']).resolve()),
         'pins': pins, 'artifacts': spec['artifacts'],
         'expected_epoch': read(pins['core_binding']['path'])['epoch'], 'boot_id': boot_id(),
         'execution_authorized': not archival,
         'observation_seconds': spec.get('observation_seconds', dict(root=110., transition=110., finalizer=30.))}
    verify_bundle(b)
    if not archival:
        require(not consumed(b), 'Cannot authorize a consumed bundle')
    write_once(output, b)
    load_bundle(output)
    return {'bundle': reference(output), 'execution_authorized': not archival, 'hardware_actions': 0}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['bind', 'plan', 'execute', 'observe', 'status', 'stop', '_ready', '_child'])
    parser.add_argument('bundle', type=Path)
    parser.add_argument('role', nargs='?', choices=ROLES)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--archival', action='store_true')
    args = parser.parse_args(argv)
    previous_handlers = {}
    try:
        if args.action == 'bind':
            require(args.output is not None, 'bind requires --output')
            print(json.dumps(bind(args.bundle, args.output, args.archival))); return 0
        b = load_bundle(args.bundle)
        if args.action in ('execute', 'observe'):
            for sig in (signal.SIGINT, signal.SIGTERM):
                previous_handlers[sig] = signal.signal(sig, request_interrupt)
        if args.action == '_child':
            return child_worker(args.bundle, args.role)
        if args.action == '_ready':
            result, code = fresh_ready(b), 0
        elif args.action == 'plan':
            verify_bundle(b)
            result, code = {'trial': b['trial'], 'execution_authorized': b['execution_authorized'],
                            'consumed_artifacts': consumed(b), 'programs': {r: role_command(b, r) for r in ROLES},
                            'hardware_actions': 0, 'full_usability_qualified': False}, 0
        elif args.action == 'status':
            result, code = status(b), 0
        elif args.action == 'stop':
            result, code = stop(b), 0
        elif args.action == 'execute':
            code, result = execute(args.bundle, b)
        else:
            verify_bundle(b)
            require(read(Path(b['run_directory']) / 'CLAIM.json')['bundle'] == reference(args.bundle), 'Claim mismatch')
            code, result = drive(args.bundle, b)
        print(json.dumps(result, ensure_ascii=False))
        return code
    except (Refusal, OSError, KeyError, ValueError, subprocess.TimeoutExpired) as error:
        print(json.dumps({'refused': True, 'error': str(error), 'no_automatic_retry': True}), file=sys.stderr)
        return 2
    finally:
        for sig, handler in previous_handlers.items():signal.signal(sig, handler)


if __name__ == '__main__':
    raise SystemExit(main())
