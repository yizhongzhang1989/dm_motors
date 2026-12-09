"""Bound RTKit RR5 scheduling for one owned, ready, timerfd producer main thread."""
import hashlib
import os
from pathlib import Path
import resource
import subprocess
import time


def configure_main_thread(process, executable_ref, launcher_ref, client, realtime):
    if type(realtime) is not bool or process.poll() is not None:
        raise ValueError('Invalid scheduling selection or exited producer')
    directory = Path('/proc') / str(process.pid)
    exe = directory.joinpath('exe').resolve()
    for path, ref in ((exe, executable_ref), (Path(launcher_ref['path']), launcher_ref)):
        if path.resolve() != Path(ref['path']).resolve() or hashlib.sha256(path.read_bytes()).hexdigest() != ref['sha256']:
            raise ValueError('Scheduling executable binding changed')
    arguments = directory.joinpath('cmdline').read_bytes().split(b'\0')[:-1]
    if arguments != [os.fsencode(arg) for arg in process.args] or arguments.count(b'--client') != 1 or arguments[arguments.index(b'--client') + 1] != client.encode():
        raise ValueError('Producer argument/client binding changed')
    start = directory.joinpath('stat').read_text().split(') ')[1].split()[19]
    def states():
        return {int(t.name): dict(policy=os.sched_getscheduler(int(t.name)),
                                 priority=os.sched_getparam(int(t.name)).sched_priority,
                                 affinity=sorted(os.sched_getaffinity(int(t.name))))
                for t in directory.joinpath('task').iterdir()}
    before = states()
    if len(before) < 2 or any(v['policy'] != os.SCHED_OTHER or v['priority'] != 0 for v in before.values()):
        raise ValueError('Ready ordinary producer threads required')
    original_limit = resource.prlimit(process.pid, resource.RLIMIT_RTTIME)
    request = None
    try:
        if realtime:
            resource.prlimit(process.pid, resource.RLIMIT_RTTIME, (100000, 100000))
            args = [str(launcher_ref['path']), '--system', '--timeout=100ms', 'call',
                    'org.freedesktop.RealtimeKit1', '/org/freedesktop/RealtimeKit1',
                    'org.freedesktop.RealtimeKit1', 'MakeThreadRealtimeWithPID', 'ttu',
                    str(process.pid), str(process.pid), '5']
            begun = time.monotonic()
            response = subprocess.run(args, capture_output=True, text=True, timeout=.150)
            request = dict(command=args, started=begun, returned=time.monotonic(),
                           returncode=response.returncode, stdout=response.stdout, stderr=response.stderr)
            if response.returncode != 0:
                raise ValueError('RTKit refused producer scheduling: ' + response.stderr)
        after = states()
        if set(after) != set(before) or process.poll() is not None or directory.joinpath('stat').read_text().split(') ')[1].split()[19] != start:
            raise ValueError('Producer identity/threads changed during scheduling')
        for tid, old in before.items():
            if tid != process.pid or not realtime:
                if after[tid] != old:
                    raise ValueError('Unselected worker scheduling changed')
            elif (after[tid]['policy'] != os.SCHED_RR | os.SCHED_RESET_ON_FORK or
                  after[tid]['priority'] != 5 or after[tid]['affinity'] != old['affinity']):
                raise ValueError('Producer main RR5/reset-on-fork not established')
        return dict(pid=process.pid, start=start, client=client, realtime=realtime,
                    executable=executable_ref, launcher=launcher_ref, before=before, after=after,
                    old_rttime=original_limit, rttime=resource.prlimit(process.pid, resource.RLIMIT_RTTIME),
                    request=request, time=time.monotonic())
    except BaseException:
        if process.poll() is None and directory.joinpath('stat').read_text().split(') ')[1].split()[19] == start:
            reset = os.sched_getscheduler(process.pid) & os.SCHED_RESET_ON_FORK
            os.sched_setscheduler(process.pid, os.SCHED_OTHER | reset, os.sched_param(0))
        raise
