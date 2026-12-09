"""Owned source/guardian main RR threads and separate ordinary middleware CPUs."""
import hashlib
import os
from pathlib import Path
import resource
import subprocess
import time


def configure_main_thread(process, executable_ref, launcher_ref, client, realtime):
    if client not in ('source','guardian'):raise ValueError('Fixed owned role required')
    priority=5 if client=='source'else 4
    selected_cpu=12 if client=='source'else 14
    middleware_cpu=13 if client=='source'else 15
    if type(realtime) is not bool or process.poll() is not None:
        raise ValueError('Invalid scheduling selection or exited producer')
    directory = Path('/proc') / str(process.pid)
    exe = directory.joinpath('exe').resolve()
    for path, ref in ((exe, executable_ref), (Path(launcher_ref['path']), launcher_ref)):
        if path.resolve() != Path(ref['path']).resolve() or hashlib.sha256(path.read_bytes()).hexdigest() != ref['sha256']:
            raise ValueError('Scheduling executable binding changed')
    arguments = directory.joinpath('cmdline').read_bytes().split(b'\0')[:-1]
    if arguments != [os.fsencode(arg) for arg in process.args] or len(arguments) != 6 or arguments[1] != b'-B' or arguments[2] != os.fsencode(Path(__file__).parent/'ac_onset_runtime.py') or arguments[3] != client.encode():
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
            if selected_cpu not in before[process.pid]['affinity']:raise ValueError('Selected owned-worker CPU unavailable')
            for tid,old in before.items():
                if tid!=process.pid:
                    if middleware_cpu not in old['affinity']:raise ValueError('Owned middleware CPU unavailable')
                    os.sched_setaffinity(tid,{middleware_cpu})
            os.sched_setaffinity(process.pid,{selected_cpu})
            resource.prlimit(process.pid, resource.RLIMIT_RTTIME, (100000, 100000))
            args = [str(launcher_ref['path']), '--system', '--timeout=100ms', 'call',
                    'org.freedesktop.RealtimeKit1', '/org/freedesktop/RealtimeKit1',
                    'org.freedesktop.RealtimeKit1', 'MakeThreadRealtimeWithPID', 'ttu',
                    str(process.pid), str(process.pid), str(priority)]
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
            if not realtime:
                if after[tid] != old:raise ValueError('Ordinary selection unexpectedly changed scheduling')
            elif tid != process.pid:
                if after[tid] != dict(policy=os.SCHED_OTHER,priority=0,affinity=[middleware_cpu]):
                    raise ValueError('Owned middleware thread isolation not established')
            elif (after[tid]['policy'] != os.SCHED_RR | os.SCHED_RESET_ON_FORK or
                  after[tid]['priority'] != priority or after[tid]['affinity'] != [selected_cpu]):
                raise ValueError('Owned main fixed RR/reset-on-fork not established')
        return dict(pid=process.pid, start=start, client=client, realtime=realtime, selected_cpu=selected_cpu, middleware_cpu=middleware_cpu,
                    executable=executable_ref, launcher=launcher_ref, before=before, after=after,
                    old_rttime=original_limit, rttime=resource.prlimit(process.pid, resource.RLIMIT_RTTIME),
                    request=request, time=time.monotonic())
    except BaseException:
        if process.poll() is None and directory.joinpath('stat').read_text().split(') ')[1].split()[19] == start:
            for tid,old in before.items():
                if directory.joinpath('task',str(tid)).exists():os.sched_setaffinity(tid,set(old['affinity']))
            reset = os.sched_getscheduler(process.pid) & os.SCHED_RESET_ON_FORK
            os.sched_setscheduler(process.pid, os.SCHED_OTHER | reset, os.sched_param(0))
        raise
