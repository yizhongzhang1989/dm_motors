"""Read-only finite sampling of named motor control, target and feedback threads."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import time

ROLES = ('motor-control', 'motor-target', 'motor-feedback')


def identity(pid):
    fields = Path('/proc', str(pid), 'stat').read_text().rsplit(') ', 1)[1].split()
    if fields[0] in ('Z', 'X'):
        raise ValueError('Observed process has exited')
    return fields[19]


def capture(pid, start_ticks, binary, binary_sha256, output, duration):
    if not 0 < duration <= 50 or identity(pid) != str(start_ticks):
        raise ValueError('Live exact process identity and finite duration required')
    proc = Path('/proc', str(pid))
    if (proc.joinpath('exe').resolve() != binary.resolve()
            or hashlib.sha256(binary.read_bytes()).hexdigest() != binary_sha256):
        raise ValueError('Driver executable identity differs')
    names = {int(p.name): p.joinpath('comm').read_text().strip()
             for p in proc.joinpath('task').iterdir()}
    selected = {'main': pid}
    for role in ROLES:
        tids = [tid for tid, name in names.items() if name == role]
        if len(tids) != 1 or tids[0] == pid:
            raise ValueError('Unique named thread required: ' + role)
        selected[role] = tids[0]
    ticks = {role: identity(tid) for role, tid in selected.items()}
    metadata = {role: dict(tid=tid, start_ticks=ticks[role],
                           policy=os.sched_getscheduler(tid),
                           priority=os.sched_getparam(tid).sched_priority,
                           affinity=sorted(os.sched_getaffinity(tid)))
                for role, tid in selected.items()}
    samples = []
    started = time.monotonic()
    while time.monotonic() < started + duration:
        before = time.monotonic_ns()
        values = {}
        for role, tid in selected.items():
            task = proc / 'task' / str(tid)
            counters = list(map(int, (task / 'schedstat').read_text().split()))
            if len(counters) != 3:
                raise ValueError('Unexpected Linux schedstat format')
            values[role] = dict(cpu_ns=counters[0], runqueue_wait_ns=counters[1],
                                schedules=counters[2], wchan=(task/'wchan').read_text().strip())
        samples.append(dict(before_ns=before, after_ns=time.monotonic_ns(), threads=values))
        if len(samples) > 50002:
            raise ValueError('Finite observation storage exhausted')
        time.sleep(max(0, .001-(time.monotonic_ns()-before)/1e9))
    if identity(pid) != str(start_ticks) or any(identity(tid) != ticks[role] for role, tid in selected.items()):
        raise ValueError('Observed process or thread identity changed')
    for role, tid in selected.items():
        if role != 'main' and (proc/'task'/str(tid)/'comm').read_text().strip() != role:
            raise ValueError('Observed thread role changed')
    result = dict(passed=True, started=started, finished=time.monotonic(), pid=pid,
                  start_ticks=str(start_ticks), binary=str(binary.resolve()), binary_sha256=binary_sha256,
                  threads=metadata, samples=samples, no_motor_io=True, no_scheduling_changes=True,
                  scope='Sampled host thread counters and wait channel; not exact syscall durations or device timestamps.')
    with output.open('x') as stream:
        json.dump(result, stream, separators=(',', ':'), allow_nan=False); stream.write('\n')
    return dict(passed=True, output=str(output), rows=len(samples), roles=list(selected))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pid', type=int, required=True)
    parser.add_argument('--start-ticks', required=True)
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--binary-sha256', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=5.)
    args = parser.parse_args()
    print(json.dumps(capture(args.pid, args.start_ticks, args.binary, args.binary_sha256,
                             args.output, args.duration)))
