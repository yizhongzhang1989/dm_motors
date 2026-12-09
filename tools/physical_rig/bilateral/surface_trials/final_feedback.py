"""Bound the number of mixed-time feedback samples at a source's final NEUTRAL.

The caller still validates contiguous feedback counts, the existing 2 ms RX
interval, the fixed 4 ms evidence deadline, matching source/request/ACK, and
every physical limit. This helper grants no withdrawal or motion authority.
"""


def accept_pending_final_feedback(first_rx, count, rx):
    if first_rx is None:
        return count == 0
    # Two distinct consecutive acquisition samples can be processed after the
    # same NEUTRAL and therefore both carry the driver's new inactive bit.
    # Keep the first sample/deadline. Never admit a third or an old duplicate.
    return count == 1 and rx > first_rx


def passive_observers_ready(rx, tx, now):
    """Both read-only observers must deliver fresh frames before READY/START."""
    return all(reader is not None and reader.sequence > 0 and reader.latest is not None
               and 0 <= now-reader.latest < .02 for reader in (rx, tx))
