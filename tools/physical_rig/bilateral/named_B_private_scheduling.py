"""Finite scheduling experiment for a directly owned, virtual-only B driver."""
import hashlib
import os
from pathlib import Path
import resource
import subprocess
import time


def threads(pid):
    return {int(p.name): dict(name=(p/'comm').read_text().strip(),
        policy=os.sched_getscheduler(int(p.name)),
        priority=os.sched_getparam(int(p.name)).sched_priority,
        affinity=sorted(os.sched_getaffinity(int(p.name))))
        for p in Path('/proc', str(pid), 'task').iterdir()}


def configure(process, binary, configuration, *, pump=lambda: None):
    import yaml
    root = Path('/proc', str(process.pid))
    fields = (root/'stat').read_text().rsplit(') ', 1)[1].split()
    if process.poll() is not None or int(fields[1]) != os.getpid():
        raise ValueError('Live directly owned child required')
    start = fields[19]
    args = [os.fsdecode(x) for x in (root/'cmdline').read_bytes().split(b'\0')[:-1]]
    parameters = yaml.safe_load(configuration.read_text())['/**']['ros__parameters']
    env = dict(x.split('=', 1) for x in (root/'environ').read_text().split('\0') if '=' in x)
    if (args != process.args or args[0] != binary['path']
            or (root/'exe').resolve() != Path(binary['path']).resolve()
            or hashlib.sha256(Path(binary['path']).read_bytes()).hexdigest() != binary['sha256']
            or args[-2:] != ['--params-file', str(configuration)]
            or not any(a.startswith('__ns:=/session2000/') for a in args)
            or parameters['require_virtual_bus'] is not True
            or not parameters['can_bus_namespace'].startswith('/session2000/')
            or parameters['motor_id'] != 2
            or env.get('ROS_DOMAIN_ID') != '211' or env.get('ROS_LOCALHOST_ONLY') != '1'
            or env.get('LD_PRELOAD')):
        raise ValueError('Exact isolated virtual B launch required')
    before = threads(process.pid)
    if any(v['policy'] != os.SCHED_OTHER or v['priority'] or v['affinity'] != [14]
           for v in before.values()):
        raise ValueError('Ordinary child threads on the private comparison CPU required')
    selected = {process.pid: 3}
    for name, priority in [('motor-control', 5), ('motor-target', 4), ('motor-feedback', 1)]:
        tids = [tid for tid, value in before.items() if value['name'] == name]
        if len(tids) != 1 or tids[0] == process.pid:
            raise ValueError('Named driver role missing: ' + name)
        selected[tids[0]] = priority
    # Discover the owned DDS data receiver, not an arbitrary transport thread.
    sockets = {}
    table = {v[9]: int(v[1].split(':')[1], 16)
             for v in (line.split() for line in (root/'net/udp').read_text().splitlines()[1:])}
    for p in (root/'fd').iterdir():
        try: link = os.readlink(p)
        except FileNotFoundError: continue
        if link.startswith('socket:[') and link[8:-1] in table:
            port = table[link[8:-1]]
            delta = port - (7400 + 250 * 211)
            if 11 <= delta < 250 and delta % 2 == 1:
                sockets[int(p.name)] = port
    receivers = {}
    end = time.monotonic() + .5
    while not receivers and time.monotonic() < end:
        for tid in before:
            if tid in selected:
                continue
            call = (root/'task'/str(tid)/'syscall').read_text().split()
            if call and call[0] in ('45', '47', '299') and int(call[1], 0) in sockets:
                receivers[tid] = dict(fd=int(call[1], 0), port=sockets[int(call[1], 0)], syscall=call)
        pump()
        time.sleep(.001)
    if not 1 <= len(receivers) <= 2:
        raise ValueError('Bounded owned DDS data receiver not identified')
    selected.update({tid: 2 for tid in receivers})
    requests = []
    prior = resource.prlimit(process.pid, resource.RLIMIT_RTTIME)
    try:
        resource.prlimit(process.pid, resource.RLIMIT_RTTIME, (100000, 100000))
        for tid, priority in selected.items():
            command = ['/usr/bin/busctl', '--system', '--timeout=100ms', 'call',
                'org.freedesktop.RealtimeKit1', '/org/freedesktop/RealtimeKit1',
                'org.freedesktop.RealtimeKit1', 'MakeThreadRealtimeWithPID', 'ttu',
                str(process.pid), str(tid), str(priority)]
            at = time.monotonic()
            response = subprocess.run(command, capture_output=True, text=True, timeout=.150)
            requests.append(dict(command=command, started=at, finished=time.monotonic(),
                                 returncode=response.returncode, stderr=response.stderr))
            if response.returncode:
                raise RuntimeError('Private realtime request refused: ' + response.stderr)
            pump()
        after = threads(process.pid)
        expected = {tid: dict(v, policy=os.SCHED_RR | os.SCHED_RESET_ON_FORK,
                             priority=selected[tid]) if tid in selected else v
                    for tid, v in before.items()}
        if after != expected or process.poll() is not None or (root/'stat').read_text().rsplit(') ', 1)[1].split()[19] != start:
            raise ValueError('Private scheduling readback or identity differs')
        return dict(passed=True, pid=process.pid, start_ticks=start, before=before, after=after,
                    selected=selected, receivers=receivers, requests=requests,
                    prior_rttime=prior, rttime=resource.prlimit(process.pid, resource.RLIMIT_RTTIME),
                    hardware_admission=False, scope='Owned virtual B only; no physical CPU layout qualification')
    except BaseException:
        if process.poll() is None and (root/'stat').read_text().rsplit(') ', 1)[1].split()[19] == start:
            for tid in selected:
                if (root/'task'/str(tid)).exists():
                    reset = os.sched_getscheduler(tid) & os.SCHED_RESET_ON_FORK
                    os.sched_setscheduler(tid, os.SCHED_OTHER | reset, os.sched_param(0))
        raise
