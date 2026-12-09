"""Controller STOP acceptance for disabled-only fault heartbeat acquisition.

The pinned controller enters STOPPING synchronously before accepting STOP.
Its next published state can lag that reply. This is not final stop confirmation:
callers must independently prove all motors disabled, and the unchanged final
predicate must still observe confirmed IDLE and its full disabled tail.
"""
import math


def accepted_stop_witness(*, source, expected_source, phase, stop_confirmed,
                          received, accepted, terminal, now):
    if not source or source != expected_source:
        return False
    if (type(phase) is not int or phase not in range(6)
            or type(stop_confirmed) is not bool):
        return False
    if not all(type(v) in (int, float) and math.isfinite(v)
               for v in (received, accepted, terminal, now)):
        return False
    if not (terminal <= accepted <= now and 0 <= now-received < .2):
        return False
    # Only an observation already received when this exact STOP was accepted
    # may predate STOPPING. A later active/unknown phase cannot justify renewal.
    if received <= accepted:
        return True
    return phase == 4 and not stop_confirmed or phase == 0 and stop_confirmed
