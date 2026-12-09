"""Classify retained pre-enable recorder gaps; never repair or requalify them."""


def startup_gaps(samples,enable):
    gaps=[]
    for before,after in zip(samples,samples[1:]):
        delta=after['feedback_count']-before['feedback_count']
        if delta==1:continue
        if not(delta>1 and before['receive_time']<after['receive_time']<enable
               and not before['target_active'] and not after['target_active']):
            raise ValueError('Typed gap/replay is not strictly within disabled pre-enable recording')
        gaps.append(dict(before=before['receive_time'],after=after['receive_time'],
                         before_count=before['feedback_count'],after_count=after['feedback_count'],missing=delta-1))
    return gaps
