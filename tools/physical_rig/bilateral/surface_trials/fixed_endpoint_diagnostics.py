"""Bounded first-rejection diagnostics; no endpoint acceptance changes or I/O."""
import copy


MAX_STATUS_WORDS = 13 + 256


def _word(value):
    if type(value) is int and 0 <= value < 2**64:
        return value
    return {'invalid_type': type(value).__name__[:64]}


def status_failure(data, observed_ns, reason):
    sequence = type(data) in (list, tuple)
    return dict(observed_ns=_word(observed_ns), reason=reason[:256],
                data=[_word(v) for v in data[:MAX_STATUS_WORDS]] if sequence else None,
                length=len(data) if sequence else None,
                truncated=sequence and len(data) > MAX_STATUS_WORDS,
                schema_type=type(data).__name__[:64])


def with_status_diagnostics(witness_type):
    class DiagnosticWitness(witness_type):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.first_rejected_status = None

        def status(self, data, observed_ns):
            try:
                return super().status(data, observed_ns)
            except (ValueError, TypeError, KeyError) as error:
                if self.first_rejected_status is None:
                    self.first_rejected_status = status_failure(data, observed_ns, str(error))
                raise

        def snapshot(self):
            result = super().snapshot()
            result['first_rejected_status'] = copy.deepcopy(self.first_rejected_status)
            return result

    return DiagnosticWitness
