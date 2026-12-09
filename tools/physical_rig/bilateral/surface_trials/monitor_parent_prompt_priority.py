"""Poll parent controls before queued work and again after fresh feedback.

Only the original nonblocking parent/signal parser is polled an extra time.
Its second poll and withdrawal-evidence pump are moved ahead of ordinary work.
Callback counts/time budgets, FIFO parsing, proof conditions and clocks remain
unchanged. Polling twice covers messages that arrive during an iteration.
"""
import ast
from monitor_parent_priority import prioritize_parent_controls as after_feedback


def prioritize_parent_controls(source):
    result=after_feedback(source)
    start=('                now = time.monotonic()\n'
           '                if pending_signal[0] is not None:\n')
    end='                # A motion proposal can arrive after the feedback read point.'
    destination=('                if not stop_batch(): runtime_trace.invoke(1, bounded_callbacks, '
                 'critical_executor,critical_count,time.monotonic,32,.00035,stop_batch)\n'
                 '                if not stop_batch(): runtime_trace.invoke(2,')
    if any(result.count(marker)!=1 for marker in (start,end,destination)):
        raise ValueError('Unexpected monitor control-loop layout')
    lo,hi,target=result.index(start),result.index(end),result.index(destination)
    if not target<lo<hi:
        raise ValueError('Parent parser is already prompt or layout changed')
    parser=result[lo:hi]
    if parser.count('monitor.parent(json.loads(line), now)')!=1:
        raise ValueError('Missing original parent parser')
    result=result[:target]+parser+result[target:]
    ast.parse(result)
    return result
