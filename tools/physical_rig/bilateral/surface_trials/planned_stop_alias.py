"""Recognize the broker's extra mode STOP routes during planned retirement."""
import math


def planned_stop_alias(frame, now, *, started, tail_ready):
    if tail_ready is not True or any(
            type(v) not in (int, float) or not math.isfinite(v)
            for v in (started, now)):
        return False
    identifier = frame.get('can_id')
    received = frame.get('received_steady')
    return (type(identifier) is int and identifier // 256 in (1, 2, 3)
            and identifier % 256 in (1, 2, 3)
            and type(received) is int and received > 0
            and 0 <= started <= received * 1e-9 <= now <= started + .25
            and frame.get('length') == 8
            and not any(frame.get(k, True) for k in ('fd', 'error', 'extended', 'rtr'))
            and list(frame.get('data', [])) == [255] * 7 + [253])
