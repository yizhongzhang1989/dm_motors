"""Move existing parent-control handling ahead of ordinary monitor work.

The transformation applies only to the known finite monitor loop. It preserves
the original parser, callback budgets, evidence clocks and deadline predicates.
It changes scheduling, not what constitutes successful withdrawal.
"""
import ast


def prioritize_parent_controls(source):
    start = ('                now = time.monotonic()\n'
             '                if pending_signal[0] is not None:\n')
    end = '                # Callbacks above can advance the evidence clock.'
    destination = '                if not stop_batch(): runtime_trace.invoke(7,'
    if any(source.count(marker) != 1 for marker in (start, end, destination)):
        raise ValueError('Unexpected monitor control-loop layout')
    lo, hi, target = source.index(start), source.index(end), source.index(destination)
    if not target < lo < hi:
        raise ValueError('Parent handling is already prioritized or layout changed')
    block = source[lo:hi]
    if "monitor.parent(json.loads(line), now)" not in block:
        raise ValueError('Missing original parent parser')
    result = source[:target] + block + source[target:lo] + source[hi:]
    ast.parse(result)
    return result
