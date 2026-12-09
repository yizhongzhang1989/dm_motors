"""Bounded parent-only event journal prototype; flush after physical cleanup.

Parent stdout is a diagnostic sink, not the monitor/producer command pipe.
No event is published to either sink during append. Encoding snapshots mutable
fields immediately. Overflow rejects the run; later logging cannot interrupt
its stop path. This module is not installed into a hardware supervisor.
"""
import json


class DeferredEventJournal:
    def __init__(self, journal, stdout, *, max_bytes=4*1024*1024, max_events=8192):
        if max_bytes <= 0 or max_events <= 0:
            raise ValueError('Positive journal limits required')
        self.journal, self.stdout = journal, stdout
        self.max_bytes, self.max_events = max_bytes, max_events
        self.lines = []
        self.bytes = 0
        self.overflow = None
        self.suppressed_after_overflow = 0
        self.flushed = False
        self.flush_started = False
        self.closed = False
        self.closure = None

    def append(self, row):
        if self.flush_started or self.closed:
            raise RuntimeError('Event journal already finalizing')
        if self.overflow is not None:
            self.suppressed_after_overflow += 1
            return
        line = json.dumps(row, allow_nan=False)+'\n'
        size = len(line.encode('utf-8'))
        if len(self.lines) >= self.max_events or self.bytes+size > self.max_bytes:
            self.overflow = dict(type='EVENT_JOURNAL_OVERFLOW', time=row['time'],
                                 retained_events=len(self.lines), retained_bytes=self.bytes)
            raise RuntimeError('Parent event journal capacity exceeded')
        self.lines.append(line)
        self.bytes += size

    def flush_after_cleanup(self, *, control_loop_finished, stop_attempts_complete,
                            physical_off, children_reaped):
        # Preserve evidence even when bounded stop/reaping attempts fail. A
        # failed closure remains unqualified; it never re-enters the control loop.
        if control_loop_finished is not True or stop_attempts_complete is not True:
            raise RuntimeError('Event journal flush requires finished loop and stop attempts')
        if type(physical_off) is not bool or type(children_reaped) is not bool:
            raise ValueError('Exact boolean closure evidence required')
        if self.flush_started or self.closed:
            raise RuntimeError('Event journal may be flushed only once')
        self.closure = dict(physical_off=physical_off, children_reaped=children_reaped)
        self.flush_started = True
        payload = ''.join(self.lines)
        if self.overflow is not None:
            payload += json.dumps(dict(self.overflow,
                suppressed_after_overflow=self.suppressed_after_overflow), allow_nan=False)+'\n'
        self.journal.write(payload)
        self.journal.flush()
        self.stdout.write(payload)
        self.stdout.flush()
        self.flushed = True
        return self.report()

    def report(self):
        return dict(retained_events=len(self.lines), retained_bytes=self.bytes,
                    capacity_events=self.max_events, capacity_bytes=self.max_bytes,
                    overflow=None if self.overflow is None else dict(self.overflow),
                    suppressed_after_overflow=self.suppressed_after_overflow,
                    flush_started=self.flush_started, flushed=self.flushed,
                    closure=None if self.closure is None else dict(self.closure),
                    qualified=self.flushed and self.overflow is None and
                    self.closure['physical_off'] and self.closure['children_reaped'])

    def close(self):
        self.closed = True
        self.journal.close()
