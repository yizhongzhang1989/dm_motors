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

ROLES = ('broker', 'A', 'B', 'C')
MAX_SECONDS = 50.
MAX_ROWS = 50002


def identity(item):
    pid = item['pid']
    if type(pid) is not int or pid <= 0:
        raise ValueError('Positive process ID required')
    fields = Path('/proc', str(pid), 'stat').read_text().rsplit(') ', 1)[1].split()
    if fields[19] != str(item['start_ticks']) or fields[0] in ('Z', 'X'):
        raise ValueError('Process exited or identity changed')


def capture(config, output):
    duration = config['duration_s']
    if (type(duration) not in (int, float) or not math.isfinite(duration)
            or not 0 < duration <= MAX_SECONDS):
        raise ValueError('Capture duration must be in (0, 50] seconds')
    if set(config['processes']) != set(ROLES):
        raise ValueError('Exactly the four current main-thread identities required')
    processes = config['processes']
    if len({v['pid'] for v in processes.values()}) != 4:
        raise ValueError('Four distinct processes required')
    realtime_cpus = set()
    for item in processes.values():
        identity(item)
        for thread in Path('/proc', str(item['pid']), 'task').iterdir():
            tid = int(thread.name)
            if os.sched_getscheduler(tid) in (os.SCHED_FIFO, os.SCHED_RR):
                realtime_cpus.update(os.sched_getaffinity(tid))
    spare = sorted(os.sched_getaffinity(0) - realtime_cpus)
    if not spare:
        raise ValueError('No observer CPU outside the real-time core affinities')
    os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
    os.sched_setaffinity(0, {spare[-1]})
    output.mkdir(exist_ok=False)
    paths = {k: Path('/proc', str(v['pid']), 'task', str(v['pid']), 'schedstat')
             for k, v in processes.items()}
    wchan_path = Path('/proc', str(processes['broker']['pid']), 'wchan')
    words = array.array('Q')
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
                 observer_pid=os.getpid(), observer_cpu=spare[-1],
                 realtime_core_cpus=sorted(realtime_cpus), no_motor_io=True)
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
            after = time.monotonic_ns()
            if rows >= MAX_ROWS:
                raise ValueError('Bounded sample storage exhausted')
            words.extend((before, after, *(n for row in values for n in row),
                          channels[wchan]))
            rows += 1
            time.sleep(max(0., .001 - (time.monotonic_ns() - before) * 1e-9))
        if stopped:
            reason = 'owner_signal'
    except Exception as exc:
        reason = 'capture_error'
        error = repr(exc)
    finally:
        finished = time.monotonic()
        with (output / 'samples.bin').open('xb') as stream:
            words.tofile(stream)
        result = dict(ready, finished=finished, reason=reason, error=error,
                      signals=stopped, rows=rows, columns=15,
                      byteorder=__import__('sys').byteorder, roles=ROLES,
                      wchan_codes=channels, field_layout='before_ns, after_ns, '
                      'four*(cpu_ns, runqueue_wait_ns, schedules), broker_wchan_code',
                      wall_seconds=finished-started, no_motor_io=True,
                      scope='Host thread counters and sampled kernel wait channel; '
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
