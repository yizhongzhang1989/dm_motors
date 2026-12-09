"""Close one verified Linux process using a stable pidfd through its exit."""
import os
from pathlib import Path
import select
import signal
import time


def close_exact_process(identity, verify_identity, timeout=7.):
    report = dict(identity=identity, requested=False, exit_observed=False)
    pid = identity['pid']
    if type(pid) is not int or pid <= 0 or not 0 < timeout <= 7.:
        raise ValueError('Invalid exact-process close request')
    if not Path('/proc', str(pid)).exists():
        return dict(report, exit_observed=True, already_absent=True,
                    observed_at=time.monotonic())
    try:
        descriptor = os.pidfd_open(pid, 0)
    except ProcessLookupError:
        return dict(report, exit_observed=True, already_absent=True,
                    observed_at=time.monotonic())
    try:
        # A pidfd opened before this check cannot later target a reused PID.
        # A mismatch never authorizes a signal, even if shutdown is suspected.
        verify_identity(identity)
        report['identity_verified_at'] = time.monotonic()
        try:
            signal.pidfd_send_signal(descriptor, signal.SIGINT, None, 0)
        except ProcessLookupError:
            report.update(exit_observed=True, exited_after_verification=True)
        else:
            report.update(requested=True, signal='SIGINT', requested_at=time.monotonic())
            poller = select.poll()
            poller.register(descriptor, select.POLLIN)
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                events = poller.poll(max(1, int((deadline-time.monotonic())*1000)))
                if events:
                    if any(flags & (select.POLLERR | select.POLLNVAL) for _, flags in events):
                        raise RuntimeError('Process exit descriptor failed')
                    if any(flags & select.POLLIN for _, flags in events):
                        report.update(exit_observed=True, pidfd_exit_observed=True)
                        break
        report['observed_at'] = time.monotonic()
        return report
    finally:
        os.close(descriptor)
