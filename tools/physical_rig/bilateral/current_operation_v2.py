#!/usr/bin/env python3
"""Public preparation, start, STOP and terminal assessment of one finite task."""
import argparse
import fcntl
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from current_operating_request import STATUS, checked, read, reference
from prepare_current_operation import put
import current_operating_session as session_api
import operation_terminal_v2 as operation_terminal
from operation_outcome import summarize
from operator_cancellation import latch


def load_module(name, selected):
    checked(selected)
    spec = importlib.util.spec_from_file_location(name, selected['path'])
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def replace_state(path, expected, state):
    if reference(path) != expected:
        raise ValueError('Concurrent operation state change')
    temporary = path.with_name(path.name + '.operation-register.tmp')
    with temporary.open('x') as stream:
        json.dump(state, stream, indent=2, ensure_ascii=False)
        stream.write('\n')
    os.replace(temporary, path)
    return reference(path)


def selected_package(state):
    package_reference = state['current_operation_frontdoor_package']
    package = read(package_reference)
    if (package['kind'] != 'current_operation_frontdoor_v2'
            or package['entry'] != reference(__file__)
            or package['terminal'] != reference(operation_terminal.__file__)
            or package['controller'] != state['current_controller_candidate']
            or package['software_qualified'] is not True
            or package['hardware_admission'] is not False):
        raise ValueError('Current qualified operation front door required')
    for item in package['files']:
        checked(item)
    return package_reference, package


def make_sequence(root, state_path, environment):
    code = """import json,sys
from pathlib import Path
p=Path(sys.argv[1]);sys.path[:0]=[str(p),str(p/'adapters')]
from workflow_common import read,ref
from prepare_execution_plan import prepare
print(json.dumps(prepare(p/'SEQUENCE.json',ref(p/'EFFECTIVE-PLAN.json'),read(Path(sys.argv[2])))))
"""
    result = subprocess.run(['/usr/bin/python3', '-B', '-c', code, str(root), str(state_path)],
                            env=environment, capture_output=True, text=True, timeout=120, check=True)
    value = json.loads(result.stdout)
    if value != reference(root / 'SEQUENCE.json'):
        raise ValueError('Selected sequence preparer returned another file')
    return value


def check_registered(state_path):
    return session_api.check(state_path)


def prepare(state_path, output, mode, stiffness, local_damping, coupling_damping):
    state_path = Path(state_path).resolve()
    with state_path.with_name(state_path.name + '.operation-lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        before = reference(state_path)
        state = read(before)
        if state['work_in_progress']:
            raise ValueError('Finish the existing operation before preparing another')
        package_reference, package = selected_package(state)
        preparer = load_module('current_operation_preparer', package['preparer'])
        freezer = load_module('current_operation_freezer', package['freezer'])
        prepared = preparer.prepare(state_path=state_path, catalog_reference=package['catalog'],
            output=output, mode=mode, stiffness=stiffness, local_damping=local_damping,
            coupling_damping=coupling_damping)
        frozen = freezer.freeze(prepared, package['preparation_qualification'])
        root = Path(prepared['path']).parent
        spec = read(reference(root / 'SEQUENCE-SPEC.json'))
        registered = dict(state, active_phase=str(root), work_in_progress=True,
                          current_phase_closed=False, current_work_sequence_case=1,
                          current_work_sequence_execution_ready=True,
                          current_remaining_execution_ready=True,
                          current_remaining_execution_package=frozen,
                          current_operator_execution_entry_ready=False,
                          current_operation_frontdoor=package_reference)
        put(root / 'REGISTRATION-INTENT.json', dict(at=time.monotonic(), state_before=before,
            frontdoor=package_reference, prepared=prepared, execution_package=frozen,
            physical_calls=0, automatic_retry=False))
        committed = replace_state(state_path, before, registered)
        try:
            sequence = make_sequence(root, state_path, read(spec['initial_environment']))
            public_entry = reference(session_api.__file__)
            session = dict(schema=1, kind='prepared_operator_session_v1', at=time.monotonic(),
                phase_directory=str(root), entry=public_entry, controller=spec['controller'],
                hardware_admission=True, automatic_retry=False, cancellation_owners_selected=True,
                sequence=sequence, runner=reference(root / 'run_sequence.py'),
                execution_package=frozen, family_packages=reference(root / 'REMAINING-FAMILIES-v2.json'),
                positioning_registry=reference(root / 'POSITIONING-PACKAGES-v2.json'),
                cancellation_component=reference(root / 'adapters/operator_cancellation.py'),
                operation_frontdoor=reference(__file__), operation_terminal=reference(operation_terminal.__file__),
                purpose='One current finite operating request; original entry, STOP and recovery')
            pins = {item['path']:item for item in read(frozen)['files']}
            if any(pins.get(item['path']) != item for item in
                   (session['operation_frontdoor'], session['operation_terminal'], public_entry)):
                raise ValueError('Public operation and terminal components must be frozen')
            session_reference = put(root / 'OPERATOR-SESSION.json', session)
            registered['current_operator_session'] = session_reference
            committed = replace_state(state_path, committed, registered)
            result = check_registered(state_path)
            if result['passed'] is not True or result['session'] != session_reference:
                raise ValueError('Actual public prepared-session check failed')
            qualification = put(root / 'EXECUTION-ADMISSION-QUALIFICATION.json', dict(
                passed=True, at=time.monotonic(), sequence=sequence, package=frozen,
                source=reference(__file__), public_check=result,
                inherited_software_qualification=package['software_qualification'],
                physical_calls=0, hardware_execution_started=False))
            return put(root / 'REGISTERED-OPERATION.json', dict(passed=True,
                at=time.monotonic(), session=session_reference, admission=qualification,
                execution_started=False, physical_calls=0, automatic_retry=False))
        except BaseException as error:
            # Registration launches only parsers/selectors. No physical owner has
            # been admitted by this front door until the final check is written.
            put(root / 'REGISTRATION-FAILURE.json', dict(at=time.monotonic(), error=repr(error),
                physical_calls=0, automatic_retry=False))
            put(root / 'CLOSED.json', dict(closed=True, passed=False,
                reason='Registration failed before start', physical_calls=0))
            replace_state(state_path, committed, state)
            raise


def bound_session(state_path):
    _, state, reference_value, session = session_api.selected_session(state_path)
    selected_package(state)
    if (session.get('operation_frontdoor') != reference(__file__)
            or session.get('operation_terminal') != reference(operation_terminal.__file__)):
        raise ValueError('Session is not registered through this operation front door')
    return reference_value, session


def start(state_path):
    session_reference, session = bound_session(state_path)
    root = Path(session['phase_directory'])
    check_registered(state_path)
    put(root / 'PUBLIC-OPERATION-START.json', dict(at=time.monotonic(), session=session_reference,
        source=reference(__file__), maximum_launches=1, automatic_retry=False))
    previous_handlers = {}
    for name in (signal.SIGINT, signal.SIGTERM):
        previous_handlers[name] = signal.signal(name, lambda *args: latch(root))
    command = ['/usr/bin/python3', '-B', session['entry']['path'], 'start', '--state', str(state_path)]
    try:
        with (root / 'PUBLIC-OPERATION.stdout').open('x') as stdout, (root / 'PUBLIC-OPERATION.stderr').open('x') as stderr:
            try:
                child = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=stdout,
                                         stderr=stderr, start_new_session=True)
            except (OSError, ValueError) as error:
                put(root / 'PUBLIC-OPERATION-SPAWN-FAILURE.json', dict(
                    at=time.monotonic(), session=session_reference, error=repr(error),
                    process_created=False, physical_calls=0))
                return operation_terminal.finish(state_path, session_reference)
            stat = Path('/proc', str(child.pid), 'stat').read_text().rsplit(') ', 1)[1].split()
            identity = dict(pid=child.pid, start_ticks=stat[19])
            put(root / 'PUBLIC-OPERATION-SPAWN.json', dict(identity=identity, session=session_reference,
                at=time.monotonic(), command=command))
            # The original finite owner has its own absolute budget and cleanup.
            # A wrapper timeout must never kill it or start a replacement owner.
            returncode = child.wait()
            put(root / 'PUBLIC-OPERATION-CHILD.json', dict(at=time.monotonic(), identity=identity,
                session=session_reference, command=command, returncode=returncode, child_exit_confirmed=True))
        return operation_terminal.finish(state_path, session_reference)
    finally:
        for name, handler in previous_handlers.items():
            signal.signal(name, handler)


def stop(state_path):
    # Preserve the previously qualified fast STOP; no package rehash in this path.
    return session_api.stop(state_path)


def finish(state_path):
    session_reference, _ = bound_session(state_path)
    return operation_terminal.finish(state_path, session_reference)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('prepare', 'check', 'start', 'stop', 'finish', 'status'))
    parser.add_argument('--state', type=Path, default=STATUS)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--mode', choices=('contact-negative', 'contact-positive', 'loaded-positive'))
    parser.add_argument('--stiffness', type=float)
    parser.add_argument('--local-damping', type=float)
    parser.add_argument('--coupling-damping', type=float, default=.35)
    args = parser.parse_args()
    if args.action == 'prepare':
        if any(value is None for value in (args.output, args.mode, args.stiffness, args.local_damping)):
            parser.error('prepare requires output, mode, stiffness and local-damping')
        result = prepare(args.state, args.output, args.mode, args.stiffness,
                         args.local_damping, args.coupling_damping)
    else:
        result = {'check':check_registered, 'start':start, 'stop':stop,
                  'finish':finish, 'status':session_api.status}[args.action](args.state)
    if args.action in ('start', 'finish'):
        result = summarize(result)
        print(json.dumps(result, allow_nan=False))
        raise SystemExit(result['exit_status'])
    print(json.dumps(result, allow_nan=False))
