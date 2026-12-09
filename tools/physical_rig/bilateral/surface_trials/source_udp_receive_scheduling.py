"""Finite RR2 policy for a directly owned, pinned FastDDS source receiver.

Call after the source READY proof and before any PROBE/enable. The caller's pump
services its existing monitor loop during bounded discovery and RealtimeKit waits.
Never call this while the motors are enabled.
No affinity, motor, broker, timestamp, heartbeat or global RT-budget changes.
"""
import hashlib
import os
from pathlib import Path
import resource
import subprocess
import time

PRIORITY = 2


def data_port(port, domain):
    if type(domain) is not int or domain not in (0, 209):
        raise ValueError('Only explicit actual0 or private209 domain accepted')
    delta = port - (7400 + 250 * domain)
    return 11 <= delta < 250 and delta % 2 == 1


def threads(pid):
    return {int(p.name): dict(name=(p/'comm').read_text().strip(),
                             policy=os.sched_getscheduler(int(p.name)),
                             priority=os.sched_getparam(int(p.name)).sched_priority,
                             affinity=sorted(os.sched_getaffinity(int(p.name))))
            for p in Path('/proc', str(pid), 'task').iterdir()}


def owned_udp(pid):
    table = {}
    for line in Path('/proc', str(pid), 'net/udp').read_text().splitlines()[1:]:
        v = line.split(); address, port = v[1].split(':')
        table[v[9]] = dict(address=address, port=int(port, 16), inode=v[9], drops=int(v[-1]))
    result = {}
    for fd in Path('/proc', str(pid), 'fd').iterdir():
        try: target = fd.readlink().as_posix()
        except FileNotFoundError: continue
        if target.startswith('socket:[') and target.endswith(']'):
            row = table.get(target[8:-1])
            if row: result[int(fd.name)] = row
    return result


def configure(process, executable, *, domain, launcher, pump=lambda: None):
    data_port(0, domain)  # Validate domain before any process mutation.
    if process.poll() is not None:
        raise ValueError('Live directly owned child required')
    pid = process.pid; root = Path('/proc', str(pid))
    stat = (root/'stat').read_text().split(') ')[1].split()
    if int(stat[1]) != os.getpid():
        raise ValueError('Refusing a process not directly owned by this caller')
    start = stat[19]
    args = (root/'cmdline').read_bytes().split(b'\0')[:-1]
    path = Path(executable['path'])
    if (args != [os.fsencode(v) for v in process.args] or not args or
            Path(os.fsdecode(args[0])).resolve() != path.resolve() or
            hashlib.sha256(path.read_bytes()).hexdigest() != executable['sha256'] or
            (root/'exe').resolve() != path.resolve()):
        raise ValueError('Owned source executable identity differs')
    command = Path(launcher['path'])
    if (command.resolve() != Path('/usr/bin/busctl').resolve() or
            hashlib.sha256(command.read_bytes()).hexdigest() != launcher['sha256']):
        raise ValueError('RealtimeKit launcher identity differs')
    env = dict(v.split('=', 1) for v in (root/'environ').read_text().split('\0') if '=' in v)
    if (env.get('ROS_DOMAIN_ID') != str(domain) or env.get('ROS_LOCALHOST_ONLY') != '0' or
            env.get('RMW_IMPLEMENTATION') != 'rmw_fastrtps_cpp' or env.get('LD_PRELOAD')):
        raise ValueError('Explicit FastDDS domain and original environment required')
    found = {}; deadline = time.monotonic() + .5
    while time.monotonic() < deadline and process.poll() is None:
        sockets = owned_udp(pid)
        for task in (root/'task').iterdir():
            tid = int(task.name)
            if tid == pid: continue
            try: call = (task/'syscall').read_text().split()
            except (FileNotFoundError, ProcessLookupError): continue
            if not call or call[0] not in ('45', '47', '299'): continue
            fd = int(call[1], 0); sock = sockets.get(fd)
            if (sock and sock['address'] in ('0100007F', '00000000') and
                    data_port(sock['port'], domain)):
                found[tid] = dict(fd=fd, socket=sock, syscall=call,
                                  wchan=(task/'wchan').read_text())
        if found: break
        pump()
        time.sleep(.001)
    if not 1 <= len(found) <= 2:
        raise RuntimeError('No uniquely bounded source UDP data receiver')
    before = threads(pid)
    if any(v['policy'] != os.SCHED_OTHER or v['priority'] for v in before.values()):
        raise ValueError('Source threads must initially be ordinary')
    record = dict(pid=pid, start_ticks=start, domain=domain, executable=executable,
                  launcher=launcher, before=before, identified=found, entered=False,
                  prior_rttime=resource.prlimit(pid, resource.RLIMIT_RTTIME), requests=[])
    try:
        # RealtimeKit requires a finite CPU watchdog. This affects only this
        # finite child; after failure its owner must reap it, not reuse it.
        resource.prlimit(pid, resource.RLIMIT_RTTIME, (100000, 100000))
        for tid in found:
            argv = [str(command), '--system', '--timeout=100ms', 'call',
                    'org.freedesktop.RealtimeKit1', '/org/freedesktop/RealtimeKit1',
                    'org.freedesktop.RealtimeKit1', 'MakeThreadRealtimeWithPID', 'ttu',
                    str(pid), str(tid), str(PRIORITY)]
            began = time.monotonic_ns()
            child = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            try:
                end = time.monotonic() + .150
                while child.poll() is None:
                    if time.monotonic() >= end:
                        raise TimeoutError('Finite source receiver scheduling request expired')
                    pump()
                    time.sleep(.0001)
                stdout, stderr = child.communicate(timeout=.1)
            finally:
                if child.poll() is None:
                    child.terminate()
                    try: child.wait(timeout=.1)
                    except subprocess.TimeoutExpired: child.kill(); child.wait(timeout=.1)
                child.stdout.close(); child.stderr.close()
            record['requests'].append(dict(command=argv, started=began, finished=time.monotonic_ns(),
                                           returncode=child.returncode, stdout=stdout, stderr=stderr))
            if child.returncode:
                raise RuntimeError('Source receiver realtime request refused: ' + stderr)
        after = threads(pid)
        expected = {tid: (dict(v, policy=os.SCHED_RR | os.SCHED_RESET_ON_FORK, priority=PRIORITY)
                          if tid in found else v) for tid, v in before.items()}
        record.update(after=after, expected=expected)
        if after != expected or process.poll() is not None or (root/'stat').read_text().split(') ')[1].split()[19] != start:
            raise RuntimeError('Only selected receiver policy may change')
        record.update(entered=True, after=after, rttime=resource.prlimit(pid, resource.RLIMIT_RTTIME),
                      scope='Owned source receiver RR2 only; main and all affinities unchanged. Finite child CPU limit. No hardware or global policy changes.')
        return record
    except BaseException as error:
        for tid in found:
            if (root/'task'/str(tid)).exists():
                reset = os.sched_getscheduler(tid) & os.SCHED_RESET_ON_FORK
                os.sched_setscheduler(tid, os.SCHED_OTHER | reset, os.sched_param(0))
        record['rollback'] = threads(pid) if root.exists() else None
        error.scheduling_record = record
        raise
