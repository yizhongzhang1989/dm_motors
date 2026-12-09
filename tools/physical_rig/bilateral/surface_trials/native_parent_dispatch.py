"""Read available native observations before a parent's implicit deadline tick.

Monitor.parent() checks deadlines before accepting PING or FINISH. Both parent
pipe read sites must therefore service the native pair first, just as the main
loop does before its explicit tick. This performs one nonblocking pair pass;
it does not wait, change timestamps, renew leases, or relax any deadline.
"""


def dispatch_parent(monitor, message, native_reader, stop_requested, clock, invoke):
    if stop_requested():
        return
    if monitor.terminal is None:
        invoke(8, native_reader.spin_pair, stop_requested)
    if stop_requested():
        return
    # Preserve the original parent's tick-before-message ordering, using time
    # sampled after the callbacks. Callback work cannot freeze deadline time.
    monitor.parent(message, clock())
