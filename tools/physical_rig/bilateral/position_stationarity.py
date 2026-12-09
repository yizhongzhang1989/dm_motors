"""Read-only research startup evidence for noisy high-bandwidth velocity reports.

This never permits motion, changes a controller guard, or sends a START itself.
The ordinary fresh-disabled checks and controller START authority still apply.
"""
import math


def position_stationarity(histories, now, after=None):
    details = {}
    qualified = math.isfinite(now)
    for axis in (1, 2):
        rows = list(histories.get(axis, []))
        valid = bool(rows) and all(math.isfinite(t) and math.isfinite(q) for t, q in rows)
        valid = valid and all(y[0] > x[0] for x, y in zip(rows, rows[1:]))
        if not valid:
            details[str(axis)] = {'qualified': False, 'reason': 'invalid acquisition history'}
            qualified = False
            continue
        end = rows[-1][0]
        rows = [(t, q) for t, q in rows if t >= end-.1 and (after is None or t > after)]
        span = rows[-1][0]-rows[0][0] if rows else 0.
        tmean = sum(t-end for t, q in rows)/len(rows) if rows else 0.
        qmean = sum(q for t, q in rows)/len(rows) if rows else 0.
        denominator = sum((t-end-tmean)**2 for t, q in rows)
        slope = (sum((t-end-tmean)*(q-qmean) for t, q in rows)/denominator
                 if denominator > 0 else None)
        travel = max(q for t, q in rows)-min(q for t, q in rows) if rows else None
        ok = (len(rows) >= 40 and span >= .09 and 0 <= now-end < .02 and
              travel <= 2*25/65535+1e-12 and slope is not None and abs(slope) < .01)
        details[str(axis)] = dict(qualified=ok, count=len(rows), span_s=span,
                                 position_range_rad=travel, ols_velocity_rad_s=slope,
                                 last_acquisition=end, age_s=now-end)
        qualified = qualified and ok
    return {'qualified': bool(qualified), 'axes': details,
            'criteria': {'window_s': .1, 'minimum_span_s': .09, 'minimum_samples': 40,
                         'maximum_position_range_rad': 2*25/65535,
                         'maximum_abs_ols_velocity_rad_s': .01, 'maximum_age_s': .02}}
