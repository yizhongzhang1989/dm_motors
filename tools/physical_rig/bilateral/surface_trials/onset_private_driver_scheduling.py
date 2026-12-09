"""Finite private-domain scheduling of parent-owned driver/broker threads.

No deployment discovery or global scheduling changes. The caller must pass a
live Popen child, its exact binary pin, and its own private fixture directory.
Driver thread names come from the separately pinned diagnostic build.
"""
import hashlib
import os
from pathlib import Path
import resource
import subprocess
import time


LAYOUT = {
    'broker': {'main': (0, 3), 'ordinary': 1},
    'A': {'main': (4, 3), 'onset-control': (2, 5),
          'onset-target': (3, 4), 'ordinary': 5},
    'C': {'main': (8, 3), 'onset-control': (6, 5),
          'onset-target': (7, 4), 'ordinary': 9},
}


def thread_states(pid):
    return {int(t.name): dict(name=t.joinpath('comm').read_text().strip(),
                             policy=os.sched_getscheduler(int(t.name)),
                             priority=os.sched_getparam(int(t.name)).sched_priority,
                             affinity=sorted(os.sched_getaffinity(int(t.name))))
            for t in Path('/proc', str(pid), 'task').iterdir()}


def configure(process, binary, launcher, role, fixture):
    if role not in LAYOUT or process.poll() is not None:
        raise ValueError('Live parent-owned private role required')
    root = Path('/proc', str(process.pid))
    start = root.joinpath('stat').read_text().split(') ')[1].split()[19]
    if int(root.joinpath('stat').read_text().split(') ')[1].split()[1]) != os.getpid():
        raise ValueError('Scheduling is restricted to direct children')
    args = root.joinpath('cmdline').read_bytes().split(b'\0')[:-1]
    expected_ns = '/session287/ac_onset/can/main' if role == 'broker' else (
        '/session287/ac_onset/motor_' + ('1' if role == 'A' else '3'))
    expected = [binary['path'], '--ros-args', '-r', '__ns:=' + expected_ns,
                '--params-file', str(Path(fixture)/(role+'.yaml')), '-r',
                '__node:=' + ('can_bus' if role == 'broker' else 'motor_controller')]
    if process.args != expected or args != [os.fsencode(v) for v in expected]:
        raise ValueError('Owned private launch binding changed')
    env = dict(item.split(b'=', 1) for item in root.joinpath('environ').read_bytes().split(b'\0') if item)
    if env.get(b'ROS_DOMAIN_ID') != b'209' or env.get(b'LD_PRELOAD') or env.get(b'RMW_FASTRTPS_PUBLICATION_MODE'):
        raise ValueError('Private synchronous driver/broker required')
    for path, ref in ((root.joinpath('exe').resolve(), binary),
                      (Path(launcher['path']), launcher)):
        if path.resolve() != Path(ref['path']).resolve() or hashlib.sha256(path.read_bytes()).hexdigest() != ref['sha256']:
            raise ValueError('Scheduling executable pin changed')
    before = thread_states(process.pid)
    if len(before) < 2 or any(v['policy'] != os.SCHED_OTHER or v['priority'] for v in before.values()):
        raise ValueError('Ready ordinary private threads required')
    layout = LAYOUT[role]
    selected = {process.pid: layout['main']}
    for name in ('onset-control', 'onset-target'):
        if name not in layout:
            continue
        tids = [tid for tid, v in before.items() if v['name'] == name]
        if len(tids) != 1 or tids[0] == process.pid:
            raise ValueError('Pinned diagnostic driver thread identity missing')
        selected[tids[0]] = layout[name]
    prior_limit = resource.prlimit(process.pid, resource.RLIMIT_RTTIME)
    requests = []
    try:
        for tid, old in before.items():
            cpu = selected[tid][0] if tid in selected else layout['ordinary']
            if cpu not in old['affinity']:
                raise ValueError('Requested private CPU unavailable')
            os.sched_setaffinity(tid, {cpu})
        resource.prlimit(process.pid, resource.RLIMIT_RTTIME, (100000, 100000))
        for tid, (cpu, priority) in selected.items():
            command = [launcher['path'], '--system', '--timeout=100ms', 'call',
                       'org.freedesktop.RealtimeKit1', '/org/freedesktop/RealtimeKit1',
                       'org.freedesktop.RealtimeKit1', 'MakeThreadRealtimeWithPID', 'ttu',
                       str(process.pid), str(tid), str(priority)]
            started = time.monotonic_ns()
            response = subprocess.run(command, capture_output=True, text=True, timeout=.150)
            requests.append(dict(command=command, started=started, finished=time.monotonic_ns(),
                                 returncode=response.returncode, stdout=response.stdout, stderr=response.stderr))
            if response.returncode:
                raise RuntimeError('Private thread scheduling refused: ' + response.stderr)
        after = thread_states(process.pid)
        if process.poll() is not None or set(after) != set(before) or root.joinpath('stat').read_text().split(') ')[1].split()[19] != start:
            raise ValueError('Private process/thread identity changed')
        for tid, value in after.items():
            expected = dict(before[tid], policy=os.SCHED_OTHER, priority=0,
                            affinity=[layout['ordinary']])
            if tid in selected:
                cpu, priority = selected[tid]
                expected.update(policy=os.SCHED_RR | os.SCHED_RESET_ON_FORK,
                                priority=priority, affinity=[cpu])
            if value != expected:
                raise ValueError('Private thread scheduling verification failed')
        return dict(role=role, pid=process.pid, start_ticks=start, before=before,
                    after=after, selected={str(tid): dict(cpu=v[0], priority=v[1]) for tid, v in selected.items()},
                    layout=layout, binary=binary, launcher=launcher, requests=requests,
                    prior_rttime=prior_limit, rttime=resource.prlimit(process.pid, resource.RLIMIT_RTTIME),
                    domain=209, synchronous_publication=True, hardware_admission=False)
    except BaseException:
        if process.poll() is None and root.joinpath('stat').read_text().split(') ')[1].split()[19] == start:
            for tid, old in before.items():
                if root.joinpath('task', str(tid)).exists():
                    reset = os.sched_getscheduler(tid) & os.SCHED_RESET_ON_FORK
                    os.sched_setscheduler(tid, os.SCHED_OTHER | reset, os.sched_param(0))
                    os.sched_setaffinity(tid, set(old['affinity']))
        raise
