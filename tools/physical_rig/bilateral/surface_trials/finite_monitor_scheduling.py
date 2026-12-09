"""Schedule only this finite monitor's main thread after ROS/IPC setup.

No motor or global scheduling operations. Other threads retain their policy and
affinity. RealtimeKit supplies RESET_ON_FORK and a100ms CPU watchdog; the caller
must leave real-time scheduling before serializing its final result.
"""
import hashlib
import os
from pathlib import Path
import resource
import subprocess
import threading
import time

CPU, PRIORITY = 12, 1


def threads():
    return {int(p.name): dict(name=p.joinpath('comm').read_text().strip(),
                             policy=os.sched_getscheduler(int(p.name)),
                             priority=os.sched_getparam(int(p.name)).sched_priority,
                             affinity=sorted(os.sched_getaffinity(int(p.name))))
            for p in Path('/proc/self/task').iterdir()}


def enter(script, launcher):
    pid = os.getpid()
    args = Path('/proc/self/cmdline').read_bytes().split(b'\0')[:-1]
    if (threading.get_native_id()!=pid or len(args)<2 or
            Path(os.fsdecode(args[1])).resolve()!=Path(script).resolve() or
            os.environ.get('ROS_DOMAIN_ID') not in ('0','209')):
        raise ValueError('Finite monitor main thread and explicit ROS domain required')
    path = Path(launcher['path'])
    if path.resolve()!=Path('/usr/bin/busctl').resolve() or hashlib.sha256(path.read_bytes()).hexdigest()!=launcher['sha256']:
        raise ValueError('RealtimeKit launcher identity differs')
    before = threads()
    if len(before)<2 or any(v['policy']!=os.SCHED_OTHER or v['priority'] for v in before.values()) or CPU not in before[pid]['affinity']:
        raise ValueError('Ordinary ROS threads and selected CPU required')
    record = dict(pid=pid,start_ticks=Path('/proc/self/stat').read_text().split(') ')[1].split()[19],
                  before=before,entered=False,cpu=CPU,priority=PRIORITY,
                  domain=int(os.environ['ROS_DOMAIN_ID']),launcher=launcher,
                  prior_rttime=resource.getrlimit(resource.RLIMIT_RTTIME))
    try:
        os.sched_setaffinity(0,{CPU})
        resource.setrlimit(resource.RLIMIT_RTTIME,(100000,100000))
        command = [str(path),'--system','--timeout=100ms','call',
                   'org.freedesktop.RealtimeKit1','/org/freedesktop/RealtimeKit1',
                   'org.freedesktop.RealtimeKit1','MakeThreadRealtimeWithPID','ttu',
                   str(pid),str(pid),str(PRIORITY)]
        start=time.monotonic_ns()
        reply=subprocess.run(command,capture_output=True,text=True,timeout=.150)
        record['request']=dict(command=command,started=start,finished=time.monotonic_ns(),
                               returncode=reply.returncode,stdout=reply.stdout,stderr=reply.stderr)
        if reply.returncode:raise RuntimeError('Monitor realtime request refused: '+reply.stderr)
        after=threads()
        expected=dict(before[pid],policy=os.SCHED_RR|os.SCHED_RESET_ON_FORK,
                      priority=PRIORITY,affinity=[CPU])
        if set(after)!=set(before) or after[pid]!=expected or any(after[t]!=before[t] for t in before if t!=pid):
            raise RuntimeError('Monitor main-only scheduling readback differs')
        record.update(entered=True,after=after,rttime=resource.getrlimit(resource.RLIMIT_RTTIME))
        return record
    except BaseException:
        reset=os.sched_getscheduler(0)&os.SCHED_RESET_ON_FORK
        os.sched_setscheduler(0,os.SCHED_OTHER|reset,os.sched_param(0))
        os.sched_setaffinity(0,set(before[pid]['affinity']))
        # A lowered hard CPU limit cannot be raised by this unprivileged child.
        # It does not constrain OTHER scheduling; this finite child then exits.
        raise


def leave(record):
    if record is None:return None
    if os.getpid()!=record['pid'] or threading.get_native_id()!=record['pid']:
        raise ValueError('Cannot alter another thread during monitor cleanup')
    record['before_leave']=threads()
    reset=os.sched_getscheduler(0)&os.SCHED_RESET_ON_FORK
    os.sched_setscheduler(0,os.SCHED_OTHER|reset,os.sched_param(0))
    os.sched_setaffinity(0,set(record['before'][record['pid']]['affinity']))
    record['after_leave']=threads()
    final=record['after_leave'][record['pid']]
    if final['policy']!=os.SCHED_OTHER|reset or final['priority'] or final['affinity']!=record['before'][record['pid']]['affinity']:
        raise RuntimeError('Monitor failed to restore ordinary scheduling')
    record['left']=True
    record['scope']='Only main thread; finite100ms realtime CPU limit and reset-on-fork retained. No motor/driver scheduling or proof deadline changes.'
    return record
