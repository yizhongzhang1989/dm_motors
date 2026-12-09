"""Pure deadlines for the B stationary diagnostic; never sends motor commands.

Each independent observer must own one instance, alongside the existing
OffProof raw/typed disabled join and two-second tail. Passing these deadlines
alone does not prove disabled hardware or qualify a trial.
"""
import math


class StopDeadline:
    axes = (2, 1, 3)
    submission_limit = .004
    fd_limit = .020
    reply_limit = .050
    source_age_limit = .020

    def __init__(self, fence):
        if type(fence) not in (int,float) or not math.isfinite(fence) or fence <= 0:
            raise ValueError('Positive finite stop fence required')
        self.fence = fence
        self.requests = {}
        self.fd = {}
        self.replies = {}
        self.failure = None

    def fail(self, reason):
        if self.failure is None:
            self.failure = reason

    def _time(self, axis, stamp, limit):
        if (type(axis) is not int or axis not in self.axes or
                type(stamp) not in (int,float) or not math.isfinite(stamp) or
                not self.fence <= stamp <= self.fence+limit):
            self.fail('Axis or stop event time outside fixed deadline')
            return False
        return True

    def submitted(self, axis, source, request_id, stamp):
        if not self._time(axis,stamp,self.submission_limit):
            return
        if (axis in self.requests or not isinstance(source,str) or not source or
                type(request_id) is not int or request_id <= 0):
            self.fail('Invalid or repeated primary DISABLE submission')
            return
        # A caller records only an actual successful nonblocking publication,
        # never a queued intent. Later emergency attempts cannot replace it.
        self.requests[axis] = dict(source=source,request_id=request_id,stamp=stamp)

    def wire_fd(self, axis, stamp, observed):
        # Caller must first verify a standard eight-byte actual TX_observed FD
        # frame and current broker identity. A TxFrame submission is insufficient.
        if not self._time(axis,stamp,self.fd_limit):
            return
        if (type(observed) not in (int,float) or not math.isfinite(observed) or
                not stamp <= observed <= self.fence+self.fd_limit or
                observed-stamp >= self.source_age_limit):
            self.fail('Late or invalid raw FD observation')
            return
        self.fd.setdefault(axis,dict(stamp=stamp,observed=observed))

    def reply(self, axis, source, request_id, success, stamp, observed):
        # Both source and receipt clocks are validated by the surrounding
        # exchange proof. Neither successful reply nor FD implies status0.
        if not self._time(axis,observed,self.reply_limit):
            return
        request=self.requests.get(axis)
        if (request is None or request['source']!=source or
                request['request_id']!=request_id or success is not True or
                type(stamp) not in (int,float) or not math.isfinite(stamp) or
                not request['stamp'] <= stamp <= observed or
                observed-stamp >= self.source_age_limit or axis in self.replies):
            self.fail('Stop reply does not match the primary DISABLE')
            return
        self.replies[axis] = dict(stamp=stamp,observed=observed)

    def tick(self, now):
        if type(now) not in (int,float) or not math.isfinite(now) or now < self.fence:
            self.fail('Invalid stop clock')
            return False
        for records,limit,label in ((self.requests,self.submission_limit,'submission'),
                                    (self.fd,self.fd_limit,'raw FD'),
                                    (self.replies,self.reply_limit,'reply')):
            if now > self.fence+limit and set(records)!=set(self.axes):
                self.fail('Missing '+label+' before deadline')
        return self.failure is None and all(set(r)==set(self.axes) for r in
                                           (self.requests,self.fd,self.replies))

    def report(self):
        return dict(fence=self.fence,requests=dict(self.requests),fd=dict(self.fd),
                    replies=dict(self.replies),failure=self.failure,
                    disabled_hardware_proved=False,off_tail_proof_required=True)
