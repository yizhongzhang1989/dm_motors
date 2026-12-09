"""Resolve existing final-sample evidence when a required callback arrives.

The original proof and four-millisecond deadline stay unchanged. A fresh clock
is read after installing evidence, so a delayed callback cannot backdate proof.
Apply only to a separately copied supervisor; this does not launch hardware.
"""
from source_priority import replace_once


def install(source):
    old = """            if self.c26.failure is not None:
                self.stop('C26 evidence: ' + self.c26.failure, now)
            return result"""
    new = """            if self.c26.failure is not None:
                self.stop('C26 evidence: ' + self.c26.failure, now)
            if self.terminal is None and self.final_samples.rows:
                resolved_at = time.monotonic()
                if self.final_samples.resolve(self.c26, resolved_at) == 'stop':
                    self.stop('Final sampled-wire withdrawal proof missing at original 4ms deadline', resolved_at)
            return result"""
    source = replace_once(source, old, new)
    old = """        self.off.compact_rx(frame)
        if self.off.failure is not None:
            self.stop('Raw disabled evidence: ' + self.off.failure, now)

    def legacy_bilateral"""
    new = """        self.off.compact_rx(frame)
        if self.off.failure is not None:
            self.stop('Raw disabled evidence: ' + self.off.failure, now)
        if self.terminal is None and self.final_samples.rows:
            resolved_at = time.monotonic()
            if self.final_samples.resolve(self.c26, resolved_at) == 'stop':
                self.stop('Final sampled-wire withdrawal proof missing at original 4ms deadline', resolved_at)

    def legacy_bilateral"""
    return replace_once(source, old, new)
