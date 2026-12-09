"""Defer cyclic collection for one finite, isolated monitor process.

Collection happens before main creates ROS endpoints. Reference counting stays
enabled. The existing monitor's callbacks, work budgets, STOP path and deadlines
are unchanged. This adapter does not authorize hardware execution.
"""

ENTRY = "if __name__ == '__main__':\n    main()\n"
WRAPPER = '''def run_monitor_with_deferred_gc():
    """Restore the inherited collector state even when main raises."""
    import gc
    originally_enabled = gc.isenabled()
    if originally_enabled:
        gc.collect()
    try:
        gc.disable()
        return main()
    finally:
        if originally_enabled:
            gc.enable()
        else:
            gc.disable()


'''
DEFERRED_ENTRY = "if __name__ == '__main__':\n    run_monitor_with_deferred_gc()\n"


def install(source):
    if source.count(ENTRY) != 1 or not source.endswith(ENTRY):
        raise ValueError('Expected one final finite-monitor entry point')
    if 'run_monitor_with_deferred_gc' in source:
        raise ValueError('Collector adapter already present')
    return source[:-len(ENTRY)] + WRAPPER + DEFERRED_ENTRY


def restore(source):
    suffix = WRAPPER + DEFERRED_ENTRY
    if source.count(WRAPPER) != 1 or not source.endswith(suffix):
        raise ValueError('Exact collector adapter suffix required')
    return source[:-len(suffix)] + ENTRY
