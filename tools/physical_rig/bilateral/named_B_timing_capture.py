"""Bounded, read-only Linux main-thread timing capture for a physical trial.

This observer issues no ROS, serial or motor commands. Samples stay in memory
until capture ends. The caller owns its process and must collect its exit.
"""
import argparse
import array
import json
import math
import os
from pathlib import Path
import signal
import time
import named_B_lifecycle_v2 as named_B

ROLES = ('broker', 'A', 'B', 'C')
MAX_SECONDS = 57.
MAX_ROWS = 57002


def identity(item):
    pid = item['pid']
    if type(pid) is not int or pid <= 0:
        raise ValueError('Positive process ID required')
    fields = Path('/proc', str(pid), 'stat').read_text().rsplit(') ', 1)[1].split()
    if fields[19] != str(item['start_ticks']) or fields[0] in ('Z', 'X'):
        raise ValueError('Process exited or identity changed')


def validate_config(config):
    if config.get('reserved_cpus') != [15] or any(type(x) is not int for x in config['reserved_cpus']):
        raise ValueError('Exact future parent CPU15 reservation required')
    duration = config['duration_s']
    if (type(duration) not in (int, float) or not math.isfinite(duration)
            or not 0 < duration <= MAX_SECONDS):
        raise ValueError('Capture duration must be in (0, 57] seconds')
    if set(config['processes']) != set(ROLES):
        raise ValueError('Exactly the four current main-thread identities required')
    processes = config['processes']
    if len({v['pid'] for v in processes.values()}) != 4:
        raise ValueError('Four distinct processes required')
    return duration, processes


def select_cpu(available, realtime_cpus, reserved_cpus):
    if reserved_cpus != [15] or any(type(x) is not int for x in reserved_cpus):
        raise ValueError('Exact future parent CPU15 reservation required')
    if any(type(x) is not int or x < 0 for x in [*available, *realtime_cpus]):
        raise ValueError('Nonnegative integer CPU identifiers required')
    spare = sorted(set(available) - set(realtime_cpus) - set(reserved_cpus))
    if not spare:
        raise ValueError('No observer CPU outside current and future realtime affinities')
    return spare[-1]


def capture(config, output):
    duration, processes = validate_config(config)
    realtime_cpus = set()
    for item in processes.values():
        identity(item)
        for thread in Path('/proc', str(item['pid']), 'task').iterdir():
            tid = int(thread.name)
            if (os.sched_getscheduler(tid) & ~os.SCHED_RESET_ON_FORK) in (os.SCHED_FIFO, os.SCHED_RR):
                realtime_cpus.update(os.sched_getaffinity(tid))
    bpid = processes['B']['pid']
    bstates = named_B.thread_states(bpid)
    named_B.validate_runtime(bpid, bstates)
    bthreads = {role: dict(pid=next(tid for tid, value in bstates.items() if value['name'] == role))
                for role in ('motor-control', 'motor-target', 'motor-feedback')}
    for role, item in bthreads.items():
        item.update(start_ticks=named_B.start_ticks(item['pid']), **bstates[item['pid']])
    observer_cpu = select_cpu(os.sched_getaffinity(0), realtime_cpus, config['reserved_cpus'])
    os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
    os.sched_setaffinity(0, {observer_cpu})
    output.mkdir(exist_ok=False)
    paths = {k: Path('/proc', str(v['pid']), 'task', str(v['pid']), 'schedstat')
             for k, v in processes.items()}
    wchan_path = Path('/proc', str(processes['broker']['pid']), 'wchan')
    words = array.array('Q')
    bwords = array.array('Q')
    bpaths = {role: Path('/proc', str(bpid), 'task', str(item['pid'])) for role, item in bthreads.items()}
    if words.itemsize != 8:
        raise ValueError('64-bit unsigned sample storage required')
    channels = {'unavailable': 0}
    stopped = []
    previous_handlers = {}

    def stop(signum, frame):
        stopped.append(signum)

    for signum in (signal.SIGINT, signal.SIGTERM):
        previous_handlers[signum] = signal.signal(signum, stop)
    started = time.monotonic()
    error = None
    reason = 'duration'
    rows = 0
    ready = dict(started=started, duration_s=duration, processes=processes,
                 observer_pid=os.getpid(), observer_cpu=observer_cpu,
                 realtime_core_cpus=sorted(realtime_cpus), reserved_cpus=config['reserved_cpus'], no_motor_io=True,
                 B_threads=bthreads, B_binary=named_B.binaries()[0], B_gap=named_B.gap_binary(named_B.binaries()[0]))
    ready_file = output / 'READY.pending'
    ready_file.write_text(json.dumps(ready, indent=2) + '\n')
    ready_file.replace(output / 'READY.json')
    try:
        while time.monotonic() < started + duration and not stopped:
            before = time.monotonic_ns()
            values = [tuple(map(int, paths[k].read_text().split())) for k in ROLES]
            if any(len(v) != 3 for v in values):
                raise ValueError('Unexpected schedstat format')
            wchan = wchan_path.read_text().strip()
            if wchan not in channels:
                channels[wchan] = len(channels)
            bvalues = []
            for role, path in bpaths.items():
                counters = tuple(map(int, (path/'schedstat').read_text().split()))
                if len(counters) != 3:
                    raise ValueError('Unexpected B thread schedstat format')
                channel = (path/'wchan').read_text().strip()
                if channel not in channels:
                    channels[channel] = len(channels)
                bvalues.extend((*counters, channels[channel]))
            after = time.monotonic_ns()
            if rows >= MAX_ROWS:
                raise ValueError('Bounded sample storage exhausted')
            words.extend((before, after, *(n for row in values for n in row),
                          channels[wchan]))
            bwords.extend((before, after, *bvalues))
            rows += 1
            time.sleep(max(0., .001 - (time.monotonic_ns() - before) * 1e-9))
        for item in bthreads.values():
            identity(item)
        if stopped:
            reason = 'owner_signal'
    except Exception as exc:
        reason = 'capture_error'
        error = repr(exc)
    finally:
        finished = time.monotonic()
        with (output / 'samples.bin').open('xb') as stream:
            words.tofile(stream)
        with (output / 'B-thread-samples.bin').open('xb') as stream:
            bwords.tofile(stream)
        result = dict(ready, B_columns=14, B_roles=list(bthreads),
                      B_field_layout='before_ns, after_ns, three*(cpu_ns, runqueue_wait_ns, schedules, wchan_code)',
                      finished=finished, reason=reason, error=error,
                      signals=stopped, rows=rows, columns=15,
                      byteorder=__import__('sys').byteorder, roles=ROLES,
                      wchan_codes=channels, field_layout='before_ns, after_ns, '
                      'four*(cpu_ns, runqueue_wait_ns, schedules), broker_wchan_code',
                      wall_seconds=finished-started, no_motor_io=True,
                      scope='Host main and named B thread counters and sampled kernel wait channels; '
                      'no syscall-duration or hardware-timestamp claim')
        (output / 'RESULT.json').write_text(json.dumps(result, indent=2) + '\n')
        for signum, handler in previous_handlers.items():
            signal.signal(signum, handler)
    return 0 if error is None else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    raise SystemExit(capture(json.loads(args.config.read_text()), args.output))
