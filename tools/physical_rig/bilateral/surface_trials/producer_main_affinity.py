"""Bind only a ready finite producer's main thread; never change other processes."""
import hashlib
import os
from pathlib import Path
import time


def bind_main_thread(process, expected_executable, client, cpu):
    if type(cpu) is not int:
        raise ValueError('CPU must be an integer')
    if process.poll() is not None:
        raise ValueError('Producer already exited')
    directory = Path('/proc') / str(process.pid)
    executable = directory.joinpath('exe').resolve()
    if (str(executable) != str(Path(expected_executable['path']).resolve()) or
            hashlib.sha256(executable.read_bytes()).hexdigest() != expected_executable['sha256']):
        raise ValueError('Producer executable differs')
    arguments = directory.joinpath('cmdline').read_bytes().split(b'\0')[:-1]
    if arguments != [os.fsencode(arg) for arg in process.args]:
        raise ValueError('Producer arguments differ')
    if arguments.count(b'--client') != 1 or arguments[arguments.index(b'--client') + 1] != client.encode():
        raise ValueError('Producer client differs')
    start = directory.joinpath('stat').read_text().split(') ')[1].split()[19]
    def masks():
        return {int(t.name): sorted(os.sched_getaffinity(int(t.name)))
                for t in directory.joinpath('task').iterdir()}
    before = masks()
    if len(before) < 2 or cpu not in before[process.pid]:
        raise ValueError('Ready multithreaded producer or selected CPU unavailable')
    if any(v != before[process.pid] for v in before.values()):
        raise ValueError('Producer thread masks already differ')
    changed = False
    try:
        os.sched_setaffinity(process.pid, {cpu})
        changed = True
        after = masks()
        if set(after) != set(before) or after[process.pid] != [cpu]:
            raise ValueError('Producer thread set or main affinity changed unexpectedly')
        if any(after[tid] != mask for tid, mask in before.items() if tid != process.pid):
            raise ValueError('DDS worker affinity changed')
        if process.poll() is not None or directory.joinpath('stat').read_text().split(') ')[1].split()[19] != start:
            raise ValueError('Producer identity changed during affinity binding')
        return dict(pid=process.pid, start=start, executable=expected_executable,
                    client=client, cpu=cpu, before=before, after=after,
                    time=time.monotonic(), scheduling_policy_unchanged=True)
    except BaseException:
        if changed and process.poll() is None and directory.joinpath('stat').read_text().split(') ')[1].split()[19] == start:
            os.sched_setaffinity(process.pid, set(before[process.pid]))
        raise
