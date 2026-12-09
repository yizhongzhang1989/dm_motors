"""Keep child diagnostic bytes in bounded memory until physical cleanup ends.

Child protocol parsing and command pipes remain synchronous and unchanged.
Only the diagnostic file sink is deferred; overflow fails the trial once and
subsequent stop processing can continue without repeated logging exceptions.
"""


class DeferredChildLog:
    def __init__(self, sink, *, max_bytes=1024 * 1024, max_records=4096):
        if type(max_bytes) is not int or type(max_records) is not int or min(max_bytes, max_records) <= 0:
            raise ValueError('Positive integer diagnostic capacities required')
        self.sink = sink
        self.max_bytes, self.max_records = max_bytes, max_records
        self.records = []
        self.bytes = 0
        self.overflow = None
        self.suppressed = 0
        self.closed = False
        self.finalizing = False
        self.flushed = False
        self.closure = None

    def write(self, data):
        if self.closed or self.finalizing:
            raise RuntimeError('Child diagnostic log already closing')
        if type(data) is not bytes:
            raise TypeError('Exact child diagnostic bytes required')
        if self.overflow is not None:
            self.suppressed += 1
            return len(data)
        if len(self.records) >= self.max_records or self.bytes + len(data) > self.max_bytes:
            self.overflow = dict(retained_records=len(self.records), retained_bytes=self.bytes)
            raise RuntimeError('Child diagnostic log capacity exceeded')
        self.records.append(data)
        self.bytes += len(data)
        return len(data)

    def flush(self):
        # Existing Child.drain calls this after each complete protocol line.
        # It must never enter the file sink while the control loop is running.
        return None

    def close(self):
        # Child reaping closes its pipes first; the finalizer owns the sink.
        self.closed = True

    def finalize(self, *, control_loop_finished, stop_attempts_complete,
                 physical_off, children_reaped):
        if control_loop_finished is not True or stop_attempts_complete is not True or not self.closed:
            raise RuntimeError('Child log requires finished control and child cleanup')
        if type(physical_off) is not bool or type(children_reaped) is not bool:
            raise ValueError('Exact boolean cleanup evidence required')
        if self.finalizing:
            raise RuntimeError('Child log may be finalized only once')
        self.finalizing = True
        self.closure = dict(physical_off=physical_off, children_reaped=children_reaped)
        try:
            payload = b''.join(self.records)
            if self.sink.write(payload) != len(payload):
                raise RuntimeError('Partial child diagnostic file write')
            self.sink.flush()
            self.flushed = True
        finally:
            self.sink.close()
        return self.report()

    def report(self):
        return dict(retained_records=len(self.records), retained_bytes=self.bytes,
                    capacity_bytes=self.max_bytes, capacity_records=self.max_records,
                    overflow=self.overflow, suppressed_after_overflow=self.suppressed,
                    child_closed=self.closed, finalizing=self.finalizing,
                    flushed=self.flushed, closure=self.closure,
                    qualified=bool(self.flushed and self.overflow is None and self.closure
                                   and self.closure['physical_off'] and self.closure['children_reaped']))


def finalize_child_logs(children, result):
    reports = {}
    for name, child in children:
        if child is None:
            continue
        try:
            reports[name] = child.log.finalize(
                control_loop_finished=True, stop_attempts_complete=True,
                physical_off=result.get('parent_stop_confirmed') is True,
                children_reaped=all(result.get(n + '_reaped') is True
                                    for n in ('producer', 'monitor', 'recorder')))
        except Exception as error:
            result['cleanup_errors'].append('Child log ' + name + ': ' + repr(error))
            reports[name] = child.log.report()
    result['child_diagnostic_logs'] = reports
    result['execution_complete'] = bool(result['execution_complete'] and
        not result['cleanup_errors'] and len(reports) == 3 and
        all(row['qualified'] for row in reports.values()))


def transform(source):
    replacements = [
        ('from contact_parent_event_journal import finalize_event_journal\n',
         'from contact_parent_event_journal import finalize_event_journal\n'
         'from deferred_child_log import DeferredChildLog, finalize_child_logs\n'),
        ("        self.log = (folder / (name + '.stdout.jsonl')).open('xb')\n",
         "        self.log = DeferredChildLog((folder / (name + '.stdout.jsonl')).open('xb'))\n"),
        ('        finalize_event_journal(journal, result)\n',
         '        finalize_event_journal(journal, result)\n'
         "        finalize_child_logs((('producer', producer), ('monitor', monitor), ('recorder', recorder)), result)\n")]
    changed = source
    for old, new in replacements:
        if changed.count(old) != 1 or new in changed:
            raise ValueError('Unexpected parent source anchor')
        changed = changed.replace(old, new)
    restored = changed
    for old, new in reversed(replacements):
        restored = restored.replace(new, old)
    if restored != source:
        raise ValueError('Unrelated parent source change')
    return changed
