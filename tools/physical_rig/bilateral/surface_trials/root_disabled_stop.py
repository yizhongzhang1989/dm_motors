"""Finite outer STOP acquisition; no target, enable or restart capability.

The caller supplies the unchanged raw-disabled geometry/freshness verifier.
Drain queued raw samples after each executor step so a single fresh burst is
not hidden behind old callbacks. Repeat only STOP, within one 500 ms window.
"""
import time


def drain_frames(subscription, callback):
    """Drain one bounded ROS queue while retaining each frame's parser stamp."""
    for _ in range(8192):
        with subscription.handle:
            sample = subscription.handle.take_message(subscription.msg_type, subscription.raw)
        if sample is None:
            return
        callback(sample[0])
    raise RuntimeError('Raw queue capacity exceeded')


class StopObservationError(RuntimeError):
    def __init__(self, message, diagnostics):
        super().__init__(message)
        self.diagnostics = diagnostics


def observe_stop(*, request, pump, drain, verify, latest, clock=time.monotonic_ns):
    sent = clock()
    deadline = sent + 500_000_000
    calls = []
    pending = None
    next_request = sent
    successful = 0
    last_rejection = None

    def report():
        return dict(broker_stop_sent_ns=sent, deadline_ns=deadline,
                    observed_ns=clock(), calls=calls,
                    latest_raw={str(a): dict(v) for a, v in latest.items()},
                    last_rejection=last_rejection)

    while clock() < deadline:
        now = clock()
        if pending is None and now >= next_request:
            calls.append(dict(sent_ns=now))
            pending = request()
            next_request = now + 10_000_000
        pump()
        drain()
        now = clock()
        if now >= deadline:
            break
        if pending is not None and pending.done():
            try:
                reply = pending.result()
            except Exception as error:
                calls[-1]['error'] = repr(error)
                raise StopObservationError('STOP service failed', report()) from error
            calls[-1].update(reply_ns=now, success=bool(reply.success), message=reply.message)
            if not reply.success:
                raise StopObservationError('STOP transport submission rejected', report())
            successful += 1
            pending = None
        if successful and pending is None:
            try:
                proof = verify(now, sent)
            except ValueError as error:
                last_rejection = str(error)
            else:
                # A slow verifier may not extend the observation deadline.
                if clock() >= deadline:
                    break
                return dict(raw_disabled=proof, **report())
    raise StopObservationError('Fresh raw ABC disabled proof exceeded 500 ms', report())
