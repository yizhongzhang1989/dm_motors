"""Private fault injection: discard first observed FD, require a later own retry."""
class ObservedFdLoss:
    def __init__(self):
        self.first = {}

    def inspect(self, axis, stamp, now, retry_marks):
        if axis not in (1, 3) or not 0 < stamp <= now:
            raise ValueError('Valid observed FD required')
        self.first.setdefault(axis, now)
        origin = self.first[axis]
        later = [q for mark in retry_marks for q in mark['requests']
                 if q['axis'] == axis and q['at'] > origin]
        request = min(later, key=lambda q: q['at']) if later else None
        accepted = request is not None and stamp >= request['at']
        return accepted, dict(axis=axis, ns=stamp, at=now, first_observed_at=origin,
                              release_request=request)
