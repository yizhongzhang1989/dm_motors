"""Bounded observations after a failed stop-tail predicate and at final result.

No callback, matcher, deadline, limit or STOP decision is changed. Queue
contents are never copied: each axis contributes only counts and timestamps.
"""

TAIL = "self.first_tail_detail = dict(now=now,proof=proof,"
RESULT = "first_tail_detail=getattr(self,'first_tail_detail',None), disabled_proof="
HELPERS = '''def bounded_tail_observations(monitor):
    observations = {}
    for axis in AXES:
        proof = monitor.off.axes[axis]
        delivered = proof['delivered']
        raw = proof['raw']
        feedback = monitor.feedbacks.get(axis) or {}
        observations[axis] = dict(
            feedback_receive_time=feedback.get('receive_time'),
            feedback_count=feedback.get('feedback_count'),
            delivered_receive_time=delivered[-1]['receive_time'] if delivered else None,
            delivered_feedback_count=delivered[-1]['feedback_count'] if delivered else None,
            raw_receive_time=raw[-1]['receive_time'] if raw else None,
            delivered_queue_length=len(delivered), raw_queue_length=len(raw),
            ordered_pairs=monitor.off.ordered_pairs[axis])
    return observations


def monitor_process_observations():
    import gc
    import resource
    return dict(cyclic_gc_enabled=gc.isenabled(),
                peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)


'''
ANCHOR = 'class Monitor:'


def install(source):
    for text in (TAIL, RESULT, ANCHOR):
        if source.count(text) != 1:
            raise ValueError('Expected one exact monitor diagnostic site')
    if 'bounded_tail_observations' in source or 'monitor_process_observations' in source:
        raise ValueError('Diagnostics already present')
    return (source.replace(ANCHOR, HELPERS + ANCHOR)
            .replace(TAIL, TAIL + 'observations=bounded_tail_observations(self),')
            .replace(RESULT, "process_observations=monitor_process_observations(), " + RESULT))


def restore(source):
    replacements = (
        (HELPERS + ANCHOR, ANCHOR),
        (TAIL + 'observations=bounded_tail_observations(self),', TAIL),
        ("process_observations=monitor_process_observations(), " + RESULT, RESULT),
    )
    for old, new in replacements:
        if source.count(old) != 1:
            raise ValueError('Exact bounded diagnostic sites required')
        source = source.replace(old, new)
    return source
