"""Offline waveform planning under the existing C probe governor.

No ROS, motor API, or hardware admission. Optimizes a restricted family on an
ideal 2 ms grid; actual CAN timing, friction, coupled mechanics, and aliasing
still require separate evaluation. A feasible result is not a safety proof.
"""

import cmath
import itertools
import json
import math

STEP_S = .002
HALF_CODE_NM = 10 / 4095
CODES = (-3, -1, 1, 3)
# Impulse state unit = one half-code held for 2 ms. The existing predictor
# checks current integral + proposed code * 4 ms against 12e6 code-ns.
PREDICTION_LIMIT = 6


def design(points):
    """Maximize the fundamental cosine over even, zero-mean waveforms.

    q[k] == q[N-1-k] and sum(q) == 0 imply zero first moment as well.
    The DP traverses the first half; the reverse half must satisfy the same
    governor constraint. This is optimal only within this symmetric family.
    """
    if type(points) is not int or points < 4 or points % 4:
        raise ValueError('A positive multiple of four points is required')
    states = {0: (0., ())}
    for k in range(points // 2):
        following = {}
        for impulse, (score, prefix) in states.items():
            for code in CODES:
                # Forward and reverse occurrences have different initial I.
                if max(abs(impulse + 2 * code), abs(-impulse + code)) > PREDICTION_LIMIT:
                    continue
                end = impulse + code
                value = score + 2 * code * math.cos(2 * math.pi * (k + .5) / points)
                if end not in following or value > following[end][0]:
                    following[end] = value, prefix + (code,)
        states = following
    if 0 not in states:
        raise ValueError('No closed feasible waveform')
    prefix = states[0][1]
    return prefix + prefix[::-1]


def metrics(codes):
    n = len(codes)
    assert n >= 4 and all(v in CODES for v in codes)
    assert tuple(codes) == tuple(codes)[::-1]
    assert sum(codes) == 0
    # Twice the first time moment in grid units, evaluated exactly.
    assert sum((2 * k + 1) * q for k, q in enumerate(codes)) == 0
    impulse = 0
    peak = 0
    predictions = []
    for code in codes:
        predictions.append(impulse + 2 * code)
        impulse += code
        peak = max(peak, abs(impulse))
    assert impulse == 0 and max(map(abs, predictions)) <= PREDICTION_LIMIT
    # Exact zero-order-hold Fourier coefficient for this ideal grid.
    phasor = sum(q * cmath.exp(-2j * math.pi * (k + .5) / n) for k, q in enumerate(codes))
    amplitude = 2 * abs(phasor) / n * math.sin(math.pi / n) / (math.pi / n) * HALF_CODE_NM
    frequency = 1 / (n * STEP_S)
    return dict(points=n, frequency_Hz=frequency, signed_half_codes=list(codes),
                native_FF_codes=[(q + 4095) // 2 for q in codes],
                fundamental_Nm=amplitude, peak_Nm=max(map(abs, codes)) * HALF_CODE_NM,
                peak_nominal_impulse_Nms=peak * STEP_S * HALF_CODE_NM,
                peak_4ms_prediction_Nms=max(map(abs, predictions)) * STEP_S * HALF_CODE_NM,
                rms_Nm=math.sqrt(sum(q*q for q in codes) / n) * HALF_CODE_NM,
                output_samples_per_cycle_at_125Hz=125 / frequency,
                nominal_governor_modifications=0,
                zeroth_and_first_moments_exactly_zero=True)


def verify_short_cases():
    """Independent exhaustive comparison for the short DP cases."""
    results = []
    for n in (4, 8, 12, 16):
        best = -math.inf
        feasible = 0
        for half in itertools.product(CODES, repeat=n//2):
            if sum(half):
                continue
            codes = half + half[::-1]
            impulse = 0
            ok = True
            for q in codes:
                if abs(impulse + 2*q) > PREDICTION_LIMIT:
                    ok = False
                    break
                impulse += q
            if ok:
                feasible += 1
                best = max(best, sum(q * math.cos(2*math.pi*(k+.5)/n) for k, q in enumerate(codes)))
        selected = design(n)
        score = sum(q * math.cos(2*math.pi*(k+.5)/n) for k, q in enumerate(selected))
        assert abs(score-best) < 1e-10
        metrics(selected)
        results.append(dict(points=n, enumerated=4**(n//2), feasible=feasible, matches_exhaustive=True))
    return results


if __name__ == '__main__':
    print(json.dumps(dict(scope='Offline ideal-grid restricted-family optimum; no hardware admission or plant calibration',
                          exhaustive_checks=verify_short_cases(),
                          candidates=[metrics(design(n)) for n in (12, 16, 24, 32, 64, 128)],
                          actual_timing_qualified=False, mechanical_response_qualified=False), indent=2))
