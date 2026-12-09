"""Atomic, nonblocking notifications; no output backlog in the capture thread."""
import json
import os
import stat
import time


class EventPipe:
    def __init__(self, fd):
        if not stat.S_ISFIFO(os.fstat(fd).st_mode):
            raise ValueError('Observer notifications require a pipe')
        self.fd = fd
        self.atomic_limit = os.fpathconf(fd, 'PC_PIPE_BUF')
        os.set_blocking(fd, False)
        self.sequence = 0
        self.counts = {}
        self.first_failure = self.last_failure = None
        self.disabled = None

    def send(self, value, *, required=False):
        kind = value['type']
        counts = self.counts.setdefault(kind, dict(attempted=0, sent=0, blocked=0, failed=0))
        counts['attempted'] += 1
        payload = (json.dumps(value, allow_nan=False)+'\n').encode()
        reason = self.disabled
        category = 'failed'
        if len(payload) > self.atomic_limit:
            reason = 'Event exceeds atomic pipe write bound'
        if reason is None:
            try:
                count = os.write(self.fd, payload)
                if count == len(payload):
                    counts['sent'] += 1
                    return True
                # This cannot happen for a nonblocking pipe write <= PIPE_BUF.
                self.disabled = reason = 'Partial atomic pipe write'
            except BlockingIOError:
                category, reason = 'blocked', 'Event pipe full'
            except OSError as error:
                reason = repr(error)
        counts[category] += 1
        failure = dict(type=kind, at_ns=time.monotonic_ns(), category=category, reason=reason)
        if self.first_failure is None:
            self.first_failure = failure
        self.last_failure = failure
        if required:
            raise RuntimeError('Required observer event unavailable: '+reason)
        return False

    def heartbeat(self, now, latest_rx):
        # Sequence counts complete messages actually enqueued, never attempts.
        sent = self.send(dict(type='HEARTBEAT', sequence=self.sequence+1,
                              time_ns=now, latest_rx=latest_rx))
        if sent:
            self.sequence += 1
        return sent

    def snapshot(self):
        return dict(nonblocking=True, atomic_limit=self.atomic_limit,
                    heartbeat_sequence=self.sequence,
                    counts={kind:dict(counts) for kind,counts in self.counts.items()},
                    first_failure=self.first_failure, last_failure=self.last_failure,
                    uninterrupted=self.first_failure is None,
                    queued_in_process=0,
                    scope='Notification transport only; parent freshness and raw/native capture qualify separately.')
