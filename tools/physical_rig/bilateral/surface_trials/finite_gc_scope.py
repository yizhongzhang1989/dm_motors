"""Keep automatic cyclic collection outside a finite observer execution.

Use only around the bounded execution of a dedicated test process. Ordinary
reference counting remains active. Restore the caller's collection policy on
both normal and exceptional exits; physical cleanup belongs inside the scope.
"""

from contextlib import contextmanager
import gc


@contextmanager
def suspend_automatic_gc():
    was_enabled = gc.isenabled()
    if was_enabled:
        gc.collect()
        gc.disable()
    try:
        yield
    finally:
        if was_enabled:
            gc.enable()
        else:
            gc.disable()
