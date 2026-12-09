"""Distinguish a transmitted disable command from confirmed disabled feedback.

Pure offline evidence selection. The parent and monitor already use the first
disabled compact RX sample; this helper binds that event without moving a
window to avoid later bad samples. No hardware commands or new tolerance.
"""
import math


def confirmed_disabled_origin(samples, *, fd_sent, parent_origin,
                              monitor_origin, duration=5.0, max_gap=.020):
    rows = [(float(t), int(status)) for t, status in samples]
    if (not rows or not all(math.isfinite(t) for t, _ in rows)
            or any(b[0] <= a[0] for a, b in zip(rows, rows[1:]))
            or not all(math.isfinite(t) for t in
                       (fd_sent, parent_origin, monitor_origin))
            or duration != 5.0 or max_gap != .020):
        raise ValueError('Original five-second evidence and ordered raw RX required')
    after = [(t, status) for t, status in rows if t >= fd_sent]
    first = next((t for t, status in after if status == 0), None)
    if first is None or not 0 <= first - fd_sent < max_gap:
        raise ValueError('No fresh disabled RX following FD transmission')
    if any(abs(first - t) > 1e-9 for t in (parent_origin, monitor_origin)):
        raise ValueError('First disabled raw RX differs from actual runtime origin')
    if any(status != 1 for t, status in after if t < first):
        raise ValueError('Faulted RX before disabled confirmation')
    tail = [(t, status) for t, status in after if t >= first]
    stop = next((i for i, row in enumerate(tail) if row[0] >= first + duration), None)
    if stop is None:
        raise ValueError('Missing complete five-second disabled RX coverage')
    tail = tail[:stop + 1]
    if any(status != 0 for _, status in tail):
        raise ValueError('Enabled or faulted RX after confirmed disabled origin')
    gap = max((b[0] - a[0] for a, b in zip(tail, tail[1:])), default=math.inf)
    if gap >= max_gap:
        raise ValueError('Disabled RX observation gap exceeds original bound')
    return dict(passed=True, origin=first, fd_sent=fd_sent,
                confirmation_delay_s=first-fd_sent,
                feedback_before_confirmation=[dict(time=t, status=s)
                                             for t, s in after if t < first],
                raw_samples=len(tail), last_raw=tail[-1][0], max_gap_s=gap,
                duration_s=duration, runtime_origins_verified=True,
                origin_kind='first_disabled_raw_RX_after_FD_TX',
                window_not_shortened=True, hardware_admission=False)
