"""Reduce a diagnostic pulse before its estimated impulse grows too far.

This estimate assumes the last observed code persists until now; it is not an
uncertainty bound. The separate conservative 75 uNm s observer is unchanged.
"""
HORIZON_NS = 4_000_000
# 29.30402930 uNm s leaves 45.696 uNm s below the independent 75 uNm s budget.
# The old 48.84 uNm s estimate left insufficient room for a measured 4.7 ms
# inter-frame gap. This planning margin is still not a delivery-time guarantee.
PREDICTION_LIMIT_CODE_NS = 12_000_000


def govern(code, guard, now_ns):
    if type(code) is not int or code not in (2046, 2047, 2048, 2049):
        raise ValueError('Probe torque code required')
    if (guard.enabled_at is None or guard.disabled_at is not None or
            type(now_ns) is not int or now_ns < guard.last_tx):
        raise ValueError('Active observed input and monotonic source time required')
    current = guard.code_time + guard.signed_code * (now_ns - guard.last_tx)
    proposed = 2 * code - 4095
    predicted = current + proposed * HORIZON_NS
    selected = code
    if proposed > 0 and predicted > PREDICTION_LIMIT_CODE_NS:
        selected = 2047
    elif proposed < 0 and predicted < -PREDICTION_LIMIT_CODE_NS:
        selected = 2048
    return selected, dict(at=now_ns, requested=code, selected=selected,
                          current_estimate=current, predicted=predicted,
                          last_tx=guard.last_tx, observed_integral=guard.code_time,
                          observed_code=guard.signed_code)
