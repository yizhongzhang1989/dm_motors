"""Exact named-B version selection and owned-child scheduling for disabled startup.

The lifecycle owner retains all admission, wire, STOP and rollback authority.
This module neither launches a process nor issues motor commands.
"""
import hashlib
import json
import os
from pathlib import Path
import resource
import subprocess
import time

WORKSPACE = Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact')
CANDIDATE = {'path': str(WORKSPACE / 'session1999-B-thread-and-operation-report001/B-NAMED-THREAD-CANDIDATE.json'),
             'sha256': '973b85f4e0926371d5f1bdf46aa2dc03d93a98675b6336e6960a8eea2a2a5b16'}
GAP_CANDIDATE = {'path': str(WORKSPACE / 'session2001-B-named-lifecycle001/B-GAP-CANDIDATE.json'),
                 'sha256': 'a3b4ce2acd71b87cf941d3ff1ca272dcf3b6081ebce5bf2bec25070076f4e973'}
CPU = 14
PRIORITIES = {'main': 3, 'motor-control': 5, 'motor-target': 4, 'motor-feedback': 1}


def checked(reference):
    path = Path(reference['path'])
    if hashlib.sha256(path.read_bytes()).hexdigest() != reference['sha256']:
        raise ValueError('Named B pin changed: ' + str(path))
    return path


def binaries():
    candidate = json.loads(checked(CANDIDATE).read_text())
    if candidate['completed'] is not True:
        raise ValueError('Completed named B build required')
    for key in ('binary', 'original_binary'):
        checked(candidate[key])
    return candidate['binary'], candidate['original_binary']


def select_row(row, purpose):
    """Select named B for startup, original B for normal restoration only."""
    if row['name'] != 'B' or purpose not in ('startup', 'restoration'):
        raise ValueError('Explicit B lifecycle selection required')
    named, original = binaries()
    old = dict(path=row['old_identity']['program'], sha256=row['old_identity']['program_sha256'])
    if old not in (named, original) or row['candidate_binary'] != old:
        raise ValueError('Unrecognized current B version')
    if row['candidate_command'][0] != old['path']:
        raise ValueError('B command and current version differ')
    chosen = named if purpose == 'startup' else original
    old_environment = json.loads(checked(row['candidate_environment']).read_text())
    validate_environment(old, old_environment, private=False)
    validate_environment(old, json.loads(checked(row['rollback_environment']).read_text()), private=False)
    selected_environment = dict(old_environment, LD_PRELOAD=gap_binary(chosen)['path'])
    validate_environment(chosen, selected_environment, private=False)
    path = Path(row['candidate_environment']['path']).with_name('B-selected-environment.json')
    with path.open('x') as stream:
        json.dump(selected_environment, stream, indent=2); stream.write('\n')
    row['candidate_environment'] = dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    row['candidate_binary'] = chosen
    row['candidate_command'] = [chosen['path'], *row['candidate_command'][1:]]
    return row


def validate_row(row, original, purpose):
    named, baseline = binaries()
    if original != baseline or purpose not in ('startup', 'restoration'):
        raise ValueError('B baseline or lifecycle purpose changed')
    expected = named if purpose == 'startup' else baseline
    old = dict(path=row['old_identity']['program'], sha256=row['old_identity']['program_sha256'])
    if (row['name'] != 'B' or old not in (named, baseline)
            or row['candidate_binary'] != expected
            or row['candidate_command'][0] != expected['path']
            or row['rollback_command'] != row['old_identity']['args']):
        raise ValueError('Exact candidate and original B rollback required')
    validate_environment(expected, json.loads(checked(row['candidate_environment']).read_text()), private=False)
    validate_environment(old, json.loads(checked(row['rollback_environment']).read_text()), private=False)


def thread_states(pid):
    return {int(t.name): dict(name=(t/'comm').read_text().strip(),
        policy=os.sched_getscheduler(int(t.name)),
        priority=os.sched_getparam(int(t.name)).sched_priority,
        affinity=sorted(os.sched_getaffinity(int(t.name))))
        for t in Path('/proc', str(pid), 'task').iterdir()}


def start_ticks(pid):
    fields = Path('/proc', str(pid), 'stat').read_text().rsplit(') ', 1)[1].split()
    if fields[0] in ('Z', 'X'):
        raise ValueError('B process or thread exited')
    return fields[19]


def named_priorities(pid, states):
    selected = {pid: PRIORITIES['main']}
    for role, priority in PRIORITIES.items():
        if role == 'main':
            continue
        tids = [tid for tid, state in states.items() if state['name'] == role]
        if len(tids) != 1 or tids[0] == pid:
            raise ValueError('Unique named B thread required: ' + role)
        selected[tids[0]] = priority
    return selected


def receivers(pid, states, excluded, domain, pump):
    root = Path('/proc', str(pid))
    table = {v[9]: int(v[1].split(':')[1], 16)
             for v in (line.split() for line in (root/'net/udp').read_text().splitlines()[1:])}
    sockets = {}
    for path in (root/'fd').iterdir():
        try:
            link = os.readlink(path)
        except FileNotFoundError:
            continue
        if link.startswith('socket:[') and link[8:-1] in table:
            port = table[link[8:-1]]
            delta = port - (7400 + 250 * domain)
            if 11 <= delta < 250 and delta % 2 == 1:
                sockets[int(path.name)] = port
    found = {}
    deadline = time.monotonic() + .5
    while not found and time.monotonic() < deadline:
        for tid in states:
            if tid in excluded:
                continue
            call = (root/'task'/str(tid)/'syscall').read_text().split()
            if call and call[0] in ('45', '47', '299') and int(call[1], 0) in sockets:
                found[tid] = dict(fd=int(call[1], 0), port=sockets[int(call[1], 0)])
        pump()
        time.sleep(.001)
    if not 1 <= len(found) <= 2:
        raise ValueError('Owned B DDS data receivers not identified')
    return found


def configure(process, binary, launcher, fixture, *, pump=lambda: None, private=False):
    """Apply the same policy in real lifecycle or isolated qualification scope."""
    import yaml
    named, _ = binaries()
    root = Path('/proc', str(process.pid))
    if process.poll() is not None:
        raise ValueError('Live directly owned B child required')
    start = start_ticks(process.pid)
    if int((root/'stat').read_text().rsplit(') ', 1)[1].split()[1]) != os.getpid():
        raise ValueError('Direct B child ownership required')
    env = dict(x.split('=', 1) for x in (root/'environ').read_text().split('\0') if '=' in x)
    args = [os.fsdecode(x) for x in (root/'cmdline').read_bytes().split(b'\0')[:-1]]
    parameters = Path(fixture)/'B.yaml'
    values = next(iter(yaml.safe_load(parameters.read_text()).values()))['ros__parameters']
    namespace = args[5].removeprefix('__ns:=') if len(args) == 8 else ''
    prefix = namespace.removesuffix('/motor_2')
    expected = [named['path'], '--ros-args', '-r', '__node:=motor_controller', '-r',
                '__ns:=' + namespace, '--params-file', str(parameters)]
    scoped = (env.get('ROS_DOMAIN_ID') == '209' and env.get('ROS_LOCALHOST_ONLY') == '1'
              and namespace.endswith('/motor_2') and prefix.startswith('/session2002/')
              and values.get('require_virtual_bus') is True
              and values.get('physical_fault_observation') is False
              and values.get('can_bus_namespace') == prefix + '/can/main') if private else (
              env.get('ROS_DOMAIN_ID') == '0' and env.get('ROS_LOCALHOST_ONLY') == '0'
              and namespace == '/motor_2' and values.get('require_virtual_bus') is False
              and values.get('physical_fault_observation') is True
              and values.get('can_bus_namespace') == '/can/main')
    if (binary != named or (root/'exe').resolve() != checked(named).resolve()
            or process.args != expected or args != expected or not scoped
            or values.get('motor_id') != 2):
        raise ValueError('Exact named B launch and explicit endpoint scope required')
    validate_environment(binary, env, private=private)
    validate_loaded_gap(binary, (root/'maps').read_text())
    checked(launcher)
    if Path(launcher['path']).resolve() != Path('/usr/bin/busctl').resolve():
        raise ValueError('Pinned RealtimeKit busctl required')
    before = thread_states(process.pid)
    if any(v['policy'] != os.SCHED_OTHER or v['priority'] or CPU not in v['affinity']
           for v in before.values()):
        raise ValueError('Ordinary B threads with selected CPU available required')
    selected = named_priorities(process.pid, before)
    receive = receivers(process.pid, before, selected, 209 if private else 0, pump)
    selected.update({tid: 2 for tid in receive})
    ticks = {tid: start_ticks(tid) for tid in before}
    if thread_states(process.pid) != before:
        raise ValueError('B thread set changed during selection')
    requests = []
    prior_limit = resource.prlimit(process.pid, resource.RLIMIT_RTTIME)
    try:
        for tid in before:
            os.sched_setaffinity(tid, {CPU})
        resource.prlimit(process.pid, resource.RLIMIT_RTTIME, (100000, 100000))
        for tid, priority in selected.items():
            command = [launcher['path'], '--system', '--timeout=100ms', 'call',
                'org.freedesktop.RealtimeKit1', '/org/freedesktop/RealtimeKit1',
                'org.freedesktop.RealtimeKit1', 'MakeThreadRealtimeWithPID', 'ttu',
                str(process.pid), str(tid), str(priority)]
            at = time.monotonic()
            response = subprocess.run(command, capture_output=True, text=True, timeout=.150)
            requests.append(dict(command=command, started=at, finished=time.monotonic(),
                                 returncode=response.returncode, stderr=response.stderr))
            if response.returncode:
                raise RuntimeError('Named B realtime request refused: ' + response.stderr)
            pump()
        after = thread_states(process.pid)
        expected_states = {tid: dict(v, affinity=[CPU],
            policy=(os.SCHED_RR | os.SCHED_RESET_ON_FORK) if tid in selected else os.SCHED_OTHER,
            priority=selected.get(tid, 0)) for tid, v in before.items()}
        if (process.poll() is not None or start_ticks(process.pid) != start
                or any(start_ticks(tid) != tick for tid, tick in ticks.items())
                or after != expected_states):
            raise ValueError('Named B scheduling identity or readback differs')
        return dict(passed=True, pid=process.pid, start_ticks=start, binary=binary, gap=gap_binary(binary),
            launcher=launcher, before=before, after=after, selected=selected, receivers=receive,
            requests=requests, cpu=CPU, prior_rttime=prior_limit,
            rttime=resource.prlimit(process.pid, resource.RLIMIT_RTTIME), private=private,
            hardware_admission=False)
    except BaseException:
        if process.poll() is None and start_ticks(process.pid) == start:
            for tid, old in before.items():
                if (root/'task'/str(tid)).exists() and start_ticks(tid) == ticks[tid]:
                    reset = os.sched_getscheduler(tid) & os.SCHED_RESET_ON_FORK
                    os.sched_setscheduler(tid, os.SCHED_OTHER | reset, os.sched_param(0))
                    os.sched_setaffinity(tid, set(old['affinity']))
        raise


def validate_restored(binary, pid, current, record):
    """Independent finalizer checks both named and original B outcomes."""
    named, original = binaries()
    states = {int(k): v for k, v in current.items()}
    validate_loaded_gap(binary, Path('/proc', str(pid), 'maps').read_text())
    if binary == original:
        if any(v['policy'] != os.SCHED_OTHER or v['priority'] != 0
               or v['affinity'] != list(range(16)) for v in states.values()):
            raise ValueError('Original B ordinary scheduling was not restored')
        return False
    if binary != named or not record or record.get('passed') is not True or record.get('gap') != gap_binary(named):
        raise ValueError('Named B scheduling receipt required')
    selected = named_priorities(pid, states)
    receive = {int(k): v for k, v in record['receivers'].items()}
    if (record['binary'] != named or record['pid'] != pid or record['private'] is not False
            or record['start_ticks'] != start_ticks(pid)
            or not 1 <= len(receive) <= 2 or set(receive) & set(selected)
            or not set(receive) <= set(states)):
        raise ValueError('Actual B receipt identity or DDS roles differ')
    selected.update({tid: 2 for tid in receive})
    if (tuple(record['rttime']) != (100000, 100000)
            or resource.prlimit(pid, resource.RLIMIT_RTTIME) != (100000, 100000)):
        raise ValueError('Finite B realtime limit required')
    for tid, state in states.items():
        policy = os.SCHED_RR | os.SCHED_RESET_ON_FORK if tid in selected else os.SCHED_OTHER
        if (state['policy'] != policy or state['priority'] != selected.get(tid, 0)
                or state['affinity'] != [CPU]):
            raise ValueError('Actual B policy or affinity differs')
    if states != {int(k): v for k, v in record['after'].items()}:
        raise ValueError('Actual B threads differ from the completed scheduling')
    return True


def validate_runtime(pid, current):
    """Validate named B at the existing parent/monitor core identity gate."""
    named, _ = binaries()
    if Path('/proc', str(pid), 'exe').resolve() != checked(named).resolve():
        raise ValueError('Runtime requires exact named B executable')
    validate_loaded_gap(named, Path('/proc', str(pid), 'maps').read_text())
    states = {int(k): v for k, v in current.items()}
    selected = named_priorities(pid, states)
    receive = [tid for tid, state in states.items() if tid not in selected
               and state['policy'] == os.SCHED_RR | os.SCHED_RESET_ON_FORK
               and state['priority'] == 2]
    if not 1 <= len(receive) <= 2:
        raise ValueError('Runtime B DDS thread count differs')
    selected.update({tid: 2 for tid in receive})
    for tid, state in states.items():
        policy = os.SCHED_RR | os.SCHED_RESET_ON_FORK if tid in selected else os.SCHED_OTHER
        if (state['policy'] != policy or state['priority'] != selected.get(tid, 0)
                or state['affinity'] != [CPU]):
            raise ValueError('Runtime B named policy differs')
    if resource.prlimit(pid, resource.RLIMIT_RTTIME) != (100000, 100000):
        raise ValueError('Runtime B realtime CPU limit differs')
    return True


def gap_binary(binary):
    named, original = binaries()
    build = json.loads(checked(GAP_CANDIDATE).read_text())
    if (build.get('completed') is not True or build['allowed_physical_program'] != named
            or build['source_algorithm_identical'] is not True):
        raise ValueError('Exact B GAP build binding required')
    if binary not in (named, original):
        raise ValueError('Unknown B executable for GAP selection')
    result = build['binary'] if binary == named else build['original_binary']
    checked(result)
    return result


def validate_environment(binary, env, *, private):
    gap = gap_binary(binary)
    if (env.get('ROS_DOMAIN_ID') != ('209' if private else '0')
            or env.get('ROS_LOCALHOST_ONLY') != ('1' if private else '0')
            or env.get('LD_PRELOAD') != gap['path']
            or env.get('DM_GAP_RANGE_SCOPE') != 'dm-b-gap-range-20261120-v1'
            or env.get('RMW_FASTRTPS_PUBLICATION_MODE') != 'ASYNCHRONOUS'
            or env.get('DM_MOTOR_ASYNC_RX')):
        raise ValueError('Exact paired B GAP environment and explicit domain required')
    return True


def validate_loaded_gap(binary, maps):
    expected = gap_binary(binary)
    loaded = {line.split(maxsplit=5)[5] for line in maps.splitlines()
              if len(line.split(maxsplit=5)) == 6
              and Path(line.split(maxsplit=5)[5]).name == 'libselected_gap_range.so'}
    if loaded != {expected['path']}:
        raise ValueError('B executable and actual loaded GAP library differ')
    return True
