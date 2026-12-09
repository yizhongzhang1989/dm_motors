"""One fresh loaded observation for an active STOP experiment.

This selects when to request STOP. It makes no stationary-hold or physical
STOP claim. Original task guards and subsequent raw STOP auditing remain
authoritative; the prior half-second dashboard dwell is deliberately absent.
"""
from operator_loaded_observation import evaluate, snapshot


class LoadedTrigger:
    def __init__(self):
        self.fired = False

    def observe(self, sample, **selection):
        result = evaluate(sample, **selection)
        counts_valid = all(type(value) is int and value > 0
                           for value in result['feedback_counts'].values())
        ready = not self.fired and result['eligible'] and counts_valid
        if ready:
            self.fired = True
        return dict(result, ready=ready, feedback_counts_valid=counts_valid,
                    trigger='one_current_fresh_coherent_loaded_sample',
                    stationary_hold_qualified=False,
                    physical_STOP_qualified=False)
