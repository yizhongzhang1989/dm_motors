"""Read-only diagnostics for a failed independent release witness.

This changes report generation only. It never observes a packet, retries a
proof, changes a deadline, or supplies evidence to the live decision path.
The caller's cache and its own arrival timestamps remain authoritative.
"""
import math


def failed_cache(binding):
    event = binding.proposal
    stamp = event.get('host_time') if isinstance(event, dict) else None
    if type(stamp) not in (int, float) or not math.isfinite(stamp):
        return dict(available=False, reason='No valid proposed event clock')
    deadline = stamp + .004
    witness = binding.witness

    def packet(p):
        return dict(sequence=p.sequence, receive_time=p.receive_time,
                    arrival_time=p.arrival_time)

    near = witness.near
    axes = {}
    claims = event.get('axes', {})
    for axis in (1, 2, 3):
        history = list(witness.histories[axis])
        claim = claims.get(str(axis), {}) if isinstance(claims, dict) else {}
        last, count = (claim.get(k) for k in ('last_feedback_count', 'samples'))
        row = dict(cached_samples=len(history),
                   first=packet(history[0]) if history else None,
                   latest=packet(history[-1]) if history else None)
        if type(last) is int and type(count) is int and 5 <= count <= 64 and last >= count:
            wanted = range(last-count+1, last+1)
            indexed = {p.sequence: p for p in history}
            row.update(required_first=last-count+1, required_last=last,
                       missing_sequences=[n for n in wanted if n not in indexed],
                       late_sequences=[n for n in wanted if n in indexed and
                                       indexed[n].arrival_time > deadline])
            longer = [p for p in history if stamp-.100 <= p.receive_time <= stamp
                      and p.sequence <= last]
            row['longer_window'] = dict(
                samples=len(longer), first=packet(longer[0]) if longer else None,
                last=packet(longer[-1]) if longer else None,
                gap_after_sequences=[a.sequence for a, b in zip(longer, longer[1:])
                                     if b.sequence != a.sequence+1],
                late_sequences=[p.sequence for p in longer if p.arrival_time > deadline])
        else:
            row['invalid_interval_claim'] = True
        axes[str(axis)] = row
    return dict(available=True, event_time=stamp, deadline=deadline,
                last_binding_clock=binding.last_clock,
                near=packet(near) if near else None, axes=axes,
                scope='Observer cache at report time after failure; arrivals belong to this observer. '
                      'Missing cache entries do not identify transport loss. No recovered proof or deadline extension.')


def derive(base):
    class DiagnosticBinding(base):
        def report(self):
            result = super().report()
            if self.failure is not None:
                try:
                    result['failed_witness_cache'] = failed_cache(self)
                except (AttributeError, KeyError, TypeError, ValueError) as error:
                    # Diagnostics must not prevent the original failure/STOP
                    # report from being retained for malformed proposals.
                    result['failed_witness_cache'] = dict(available=False, error=repr(error))
            return result
    return DiagnosticBinding
