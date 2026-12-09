"""Cancellation primitives for a prepared bilateral workflow.

A persistent STOP blocks further preparation/motion stages, never recovery.
Active interruption targets only the original task parent, using a pidfd after
matching its start tick, complete command, interpreter and pinned script.
Signal delivery is not proof of motor disable or completed restoration.
This component is not a standalone hardware admission or emergency-stop UI.
"""
import hashlib
import json
import os
from pathlib import Path
import signal
import time


class OperationCancelled(RuntimeError):
    pass


class OwnedParentCancellation:
    """Relay a latched STOP once to a parent's original Popen child.

    The caller must be the existing task owner and attach immediately after its
    own Popen. It keeps pumping and running its original STOP/restoration code.
    The pidfd remains attached to that process even after it exits or execs.
    """
    def __init__(self, root, child):
        self.root = Path(root)
        self.child = child
        self.descriptor = os.pidfd_open(child.pid)
        self.result = dict(request_seen=False, signal_sent=False,
                           child_pid=child.pid, motors_disabled_confirmed=False)

    def poll(self):
        if self.result['request_seen'] or not (self.root/'STOP').exists():
            return
        self.result.update(request_seen=True, observed_at=time.monotonic())
        if self.child.poll() is not None:
            self.result['parent_already_exited'] = True
            return
        try:
            signal.pidfd_send_signal(self.descriptor, signal.SIGINT)
        except ProcessLookupError:
            # Exit may race the poll above. The original owner must still reap
            # it and prove motor disable; never signal a replacement PID.
            self.result['parent_exited_during_dispatch'] = True
        else:
            self.result.update(signal_sent=True, submitted_at=time.monotonic())

    def close(self):
        if self.descriptor is not None:
            os.close(self.descriptor)
            self.descriptor = None


def reference(path):
    path = Path(path).resolve()
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def checked(item):
    if (type(item) is not dict or set(item) != {'path', 'sha256'}
            or not isinstance(item['path'], str) or not Path(item['path']).is_absolute()
            or reference(item['path']) != item):
        raise ValueError('Selected cancellation input changed')
    return Path(item['path'])


def read(item):
    return json.loads(checked(item).read_text())


def require_running(root):
    if (Path(root) / 'STOP').exists():
        raise OperationCancelled('Operator STOP is latched; no next operation')


def latch(root):
    root = Path(root).resolve()
    if not root.is_dir():
        raise ValueError('Existing prepared phase directory required')
    marker = root / 'STOP'
    try:
        with marker.open('x') as stream:
            json.dump(dict(at=time.monotonic(),reason='operator cancellation'),stream)
            stream.write('\n')
    except FileExistsError:
        pass
    return dict(stop_requested=True, marker=reference(marker),
                motors_disabled_confirmed=False, restoration_confirmed=False)


def describe_parent(execution_reference, phase_directory):
    """Resolve an exact original parent; this does not admit or send a signal."""
    execution = read(execution_reference)
    task_reference = execution['task_configuration']
    task = read(task_reference)
    directory = Path(task['task_directory']).resolve()
    phase = Path(phase_directory).resolve()
    if (not directory.is_relative_to(phase) or directory == phase
            or task_reference != reference(directory / 'TASK-CONFIG.json')
            or execution_reference != reference(directory / 'EXECUTION.json')
            or execution['parent_config'] != reference(directory / 'PARENT-CONFIG.json')):
        raise ValueError('Task does not belong to this prepared phase')
    build = read(task['runtime_build'])
    pins = {r['path']: r for r in build['files']}
    supervisor = Path(task['supervisor'])
    if task['role'] == 'active':
        program = supervisor / 'parent_runner.DRAFT.py'
        arguments = ['--config', str(directory/'PARENT-CONFIG.json'), '--execute']
    elif task['role'] == 'positioning':
        program = supervisor / 'supervised_private.py'
        arguments = ['owner', str(directory/'CONFIG.json')]
    else:
        raise ValueError('Only the selected active or positioning parent can be interrupted')
    program_reference = reference(program)
    if pins.get(str(program.resolve())) != program_reference:
        raise ValueError('Parent script is not pinned by its runtime')
    spawn_reference = reference(directory/'PARENT-SPAWN.json')
    spawn = read(spawn_reference)
    return dict(phase_directory=str(phase), execution=execution_reference,
                task=task_reference, parent_spawn=spawn_reference,
                identity={k:spawn[k] for k in ('pid','start_ticks')},
                program=program_reference, interpreter=reference('/usr/bin/python3'),
                command=['/usr/bin/python3','-B',str(program),*arguments],
                role=task['role'], motors_disabled_confirmed=False)


def interrupt_parent(target):
    """Send one SIGINT to the pinned process; leave every cleanup owner alive."""
    identity = target['identity']
    if (type(identity['pid']) is not int or identity['pid'] <= 1
            or type(identity['start_ticks']) is not str
            or not identity['start_ticks'].isdigit()):
        raise ValueError('Witnessed process identity required')
    checked(target['program'])
    checked(target['interpreter'])
    pid = identity['pid']
    # No os.kill fallback: a recycled numeric PID must never receive this signal.
    descriptor = os.pidfd_open(pid)
    try:
        proc = Path('/proc', str(pid))
        fields = (proc/'stat').read_text().rsplit(') ',1)[1].split()
        command = (proc/'cmdline').read_bytes().rstrip(b'\0').decode().split('\0')
        if (fields[0] in ('Z','X') or fields[19] != identity['start_ticks']
                or command != target['command']
                or reference(proc/'exe') != target['interpreter']):
            raise ValueError('Live parent identity differs; no signal sent')
        before = time.monotonic()
        signal.pidfd_send_signal(descriptor, signal.SIGINT)
        after = time.monotonic()
    finally:
        os.close(descriptor)
    return dict(signal_sent=True, signal=int(signal.SIGINT), identity=identity,
                submitted_before=before, submitted_after=after,
                motors_disabled_confirmed=False, restoration_confirmed=False,
                cleanup_owner='Original task parent and original outer owner')
