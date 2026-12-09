"""Read existing parent controls at the start of the frozen monitor iteration.

The complete original block is moved, including the immediate withdrawal-evidence
pump. No parser, evidence clock, callback budget, or acceptance rule is changed.
Independent motion evidence may remain pending under its original 4 ms deadline.
"""
import ast


def prioritize_parent_controls(source):
    start = ('                now = time.monotonic()\n'
             '                if pending_signal[0] is not None:\n')
    end = '                # Callbacks above can advance the evidence clock.'
    destination = ('                if not stop_batch(): runtime_trace.invoke(1, bounded_callbacks, '
                   'critical_executor,critical_count,time.monotonic,32,.00035,stop_batch)\n'
                   '                if not stop_batch(): runtime_trace.invoke(2,')
    if any(source.count(marker) != 1 for marker in (start,end,destination)):
        raise ValueError('Unexpected monitor control-loop layout')
    lo, hi, target = source.index(start),source.index(end),source.index(destination)
    if not target < lo < hi:
        raise ValueError('Parent handling is already prioritized or layout changed')
    block=source[lo:hi]
    if 'monitor.parent(json.loads(line), now)' not in block:
        raise ValueError('Missing original parent parser')
    result=source[:target]+block+source[target:lo]+source[hi:]
    ast.parse(result)
    return result
