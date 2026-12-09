"""Parent-side liveness contract for the finite read-only coast collector."""


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


class ReaderWatch:
    def __init__(self):
        self.ready = self.sent = self.watched = self.latest = None
        self.sequence = 0
        self.failure = None

    def begin(self, sent_ns):
        require(self.ready is not None and self.sent is None and self.failure is None,
                'Reader WATCH requires one healthy READY')
        self.sent = sent_ns
        return f'WATCH {sent_ns}\n'

    def receive(self, value, now):
        kind = value.get('type')
        if kind == 'FAILURE':
            self.failure = str(value)
            raise RuntimeError('Post-stop reader failure: '+self.failure)
        require(kind in ('READY', 'WATCHED', 'HEARTBEAT'),
                'Post-stop reader exited or emitted invalid event: '+str(value))
        stamp = value['time_ns']
        require(type(stamp) is int and 0 <= now-stamp < 20_000_000,
                'Reader event20ms deadline')
        if kind == 'READY':
            require(self.ready is None and self.sent is None, 'Repeated reader READY')
            self.ready = stamp
            return
        require(set(value['latest_rx']) == {'1', '2', '3'} and all(
            type(t) is int and 0 <= stamp-t < 20_000_000 for t in value['latest_rx'].values()),
            'Reader heartbeat raw freshness')
        if kind == 'WATCHED':
            require(self.sent is not None and self.watched is None and value['sent_ns'] == self.sent
                    and self.sent <= stamp and now-self.sent < 20_000_000,
                    'Reader WATCH acknowledgement binding/deadline')
            self.watched = stamp
        else:
            require(self.watched is not None and value['sequence'] == self.sequence+1
                    and self.latest < stamp, 'Reader heartbeat sequence/regression')
            self.sequence += 1
        self.latest = stamp

    def check(self, now, running, eof):
        require(self.failure is None and running and not eof, 'Post-stop reader unavailable')
        if self.sent is not None:
            stamp = self.latest if self.latest is not None else self.sent
            require(0 <= now-stamp < 20_000_000, 'Reader heartbeat20ms deadline')

    def admit(self, now):
        require(self.watched is not None and self.latest is not None
                and 0 <= now-self.latest < 20_000_000 and self.failure is None,
                'ENABLE requires continuously watched post-stop reader')
