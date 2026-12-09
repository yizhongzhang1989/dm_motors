"""Resume RTKit admission after core retirement, without changing its limits.

Only the disabled recovery path may call this function. The caller must prove
that its old/candidate motor cores have retired before service activation.
The original admission checks, quiet interval and fixed 25 s deadline remain.
"""
import re
import subprocess
import time


STATE_COMMAND = [
    '/usr/bin/systemctl', 'show', 'rtkit-daemon',
    '--property=MainPID,ActiveState,SubState,ExecStart',
]
ACTIVATE_COMMAND = [
    '/usr/bin/busctl', '--system', 'call', 'org.freedesktop.DBus',
    '/org/freedesktop/DBus', 'org.freedesktop.DBus', 'StartServiceByName',
    'su', 'org.freedesktop.RealtimeKit1', '0',
]


def service_state():
    result = subprocess.run(STATE_COMMAND, capture_output=True, text=True, timeout=2)
    if result.returncode:
        raise RuntimeError('Cannot inspect RTKit: ' + result.stderr)
    state = dict(line.split('=', 1) for line in result.stdout.splitlines() if '=' in line)
    pid = int(state['MainPID'])
    if pid < 0 or not re.search(
        r'\bargv\[\]=/usr/libexec/rtkit-daemon\s*;', state['ExecStart']
    ):
        raise RuntimeError('RTKit configuration differs from the original daemon')
    return dict(pid=pid, active=state['ActiveState'], substate=state['SubState'])


def wait_recovery_quiet(rate, pump, deadline, assert_retired,
                        planned_threads=10, planned_processes=3):
    """Activate an absent default service at most once, then use original gate.

    Never restart a live daemon, change priorities/quotas, kill a process, or
    extend the admission deadline. A disappearing daemon may be retried only
    after the original inspect() failed on its /proc/<pid>/cmdline read and
    systemd independently confirms that the service is absent.
    """
    end = min(deadline, time.monotonic() + 25)
    activations = []
    while True:
        if time.monotonic() >= end:
            raise TimeoutError('Original RTKit recovery admission deadline expired')
        assert_retired()
        state = service_state()
        if state['pid'] == 0:
            if state['active'] not in ('failed', 'inactive') or activations:
                raise RuntimeError('RTKit remains unavailable; no repeated activation')
            remaining = end - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('No remaining RTKit recovery admission time')
            started = time.monotonic()
            result = subprocess.run(ACTIVATE_COMMAND, capture_output=True, text=True,
                                    timeout=min(5, remaining))
            receipt = dict(started=started, finished=time.monotonic(), before=state,
                           command=ACTIVATE_COMMAND, returncode=result.returncode,
                           stdout=result.stdout, stderr=result.stderr)
            activations.append(receipt)
            if result.returncode or result.stdout.strip() not in ('u 1', 'u 2'):
                raise RuntimeError('RTKit default service activation failed: ' + repr(receipt))
        elif state['active'] != 'active' or state['substate'] != 'running':
            raise RuntimeError('RTKit has an unexpected live service state')
        try:
            outcome = rate.wait_quiet(pump, end, planned_threads, planned_processes)
        except FileNotFoundError as error:
            if (activations or not error.filename or
                    not re.fullmatch(r'/proc/\d+/cmdline', error.filename)):
                raise
            absent = service_state()
            if absent['pid'] != 0 or absent['active'] not in ('failed', 'inactive'):
                raise
            continue
        return dict(outcome, recovery_service_activations=activations,
                    original_recovery_deadline=end, configuration_changed=False)
