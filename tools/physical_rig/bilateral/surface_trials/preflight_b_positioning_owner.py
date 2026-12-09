"""Validate the selected frozen B owner against saved entry data, without I/O.

Run with the exact task environment and the same --execution arguments as the
owner. No live snapshot, ROS initialization, process or device access is allowed.
This verifies package compatibility; it cannot admit motion or replace the live
entry check in run_positioning.py.
"""
import hashlib
import json
import os
from pathlib import Path
import sys


def reference(path):
    path = Path(path).resolve()
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def inspect():
    def deny_io(event, args):
        if event.startswith(('socket.', 'subprocess.')) or event in ('os.system', 'os.fork', 'os.posix_spawn'):
            raise RuntimeError('B owner preflight forbids network and child processes')
        if event == 'open':
            if isinstance(args[0], (str, bytes)) and os.fsdecode(args[0]).startswith('/dev/'):
                raise RuntimeError('B owner preflight forbids device access')
            if args[2] & (os.O_WRONLY | os.O_RDWR | os.O_CREAT | os.O_TRUNC | os.O_APPEND):
                raise RuntimeError('B owner preflight is read-only')
    sys.addaudithook(deny_io)
    task_path = Path(os.environ['DM_UNLOADED_TASK_CONFIG'])
    if reference(task_path)['sha256'] != os.environ['DM_UNLOADED_TASK_CONFIG_SHA256']:
        raise ValueError('Selected B task digest differs')
    task = json.loads(task_path.read_text())
    owner = Path(task['owner_bundle']['path']).parent
    sys.path.insert(0, str(owner))
    import b_positioning_task_context as context
    if Path(context.__file__).resolve() != owner/'b_positioning_task_context.py':
        raise ValueError('Selected B context import collision')
    context.prepare_imports()
    c = context.configuration()
    context.execution()
    initial = context.read(c['profile']['provenance']['fresh'])
    difference = context.verify_entry(initial)
    bundle = context.read(c['owner_bundle'])
    modules = {}
    for name in ('b_positioning_task_context', 'b_positioning_profile', 'static_held_entry',
                 'passive_return_entry', 'unloaded_runtime_context',
                 'paired_entry_boundaries', 'coherent_entry_snapshot'):
        module = sys.modules.get(name)
        if module is None:
            continue  # Historical paired readers do not import the coherent path.
        item = reference(module.__file__)
        if Path(item['path']).parent != owner or item not in bundle['files']:
            raise ValueError('B entry dependency escaped selected owner: ' + name)
        modules[name] = item
    return dict(passed=True, task_configuration=reference(task_path), owner_bundle=c['owner_bundle'],
                saved_entry=c['profile']['provenance']['fresh'], difference_codes=difference,
                loaded_modules=modules, hardware_admission=False, live_reads=0,
                source_calls=0, controller_starts=0, read_only=True)


if __name__ == '__main__':
    print(json.dumps(inspect(), allow_nan=False), flush=True)
