"""Prospective free-leg scoring for a moving master that may legitimately pause.

Keep the v5 constant-speed/task score alongside this result. This scorer uses
every declared bin; it does not select, smooth, time-shift, or discard samples.
It neither authorizes hardware nor certifies hand effort or overall usability.
"""
import math

from following_coverage import evaluate as legacy_evaluate


def evaluate(bins, *, begin, end, direction, free_verified,
             requested_stroke_rad, requested_speed,
             bin_seconds=0.1, position_bin=25 / 65535):
    if not math.isfinite(requested_stroke_rad) or requested_stroke_rad <= 4 * position_bin:
        raise ValueError("Declare a resolvable positive stroke before acquisition")
    legacy = legacy_evaluate(
        bins, begin=begin, end=end, direction=direction,
        free_verified=free_verified, requested_speed=requested_speed,
        bin_seconds=bin_seconds, position_bin=position_bin)
    details = []
    total_a = total_b = 0.0
    good = resolved_reverse = unresolved_negative = 0
    for index, row in enumerate(bins):
        if not row.get("completed", True):
            details.append(dict(index=index, completed=False))
            continue
        da, db = row["A_delta"], row["B_delta"]
        # Two displacement differences use four quantized positions. With
        # +/- half a native code per position, their quantization-only error
        # scale is two codes. Above four codes of A motion this is exactly
        # the previous +/-50% progress requirement.
        limit = max(0.5 * abs(da), 2 * position_bin)
        error = db - da
        okay = abs(error) <= limit + 1e-12
        reverse = direction * db < -position_bin - 1e-12
        small_negative = direction * db < 0 and not reverse
        good += int(okay)
        resolved_reverse += int(reverse)
        unresolved_negative += int(small_negative)
        total_a += direction * da
        total_b += direction * db
        details.append(dict(index=index, completed=True,
                            response_error_rad=error, error_limit_rad=limit,
                            response_supported=okay,
                            reverse_beyond_native_quantization=reverse,
                            unresolved_negative=small_negative))
    count = legacy["total_bins"]
    observed = legacy["complete_window"] and bool(free_verified)
    # This applies the existing 20% requested-speed tolerance to integrated
    # task stroke. It does NOT certify constant-speed coverage; retain that
    # original, separately reported test without changing its denominator.
    stroke_complete = (observed and
                       0.8 * requested_stroke_rad <= total_a <= 1.2 * requested_stroke_rad)
    net_ratio = total_b / total_a if total_a > 4 * position_bin else None
    response_ok = good / count >= 0.9 and resolved_reverse / count <= 0.01
    net_ok = net_ratio is not None and 0.5 <= net_ratio <= 1.5
    qualified = bool(stroke_complete and response_ok and net_ok)
    return dict(
        legacy=legacy, complete_and_free=observed,
        declared_stroke_rad=requested_stroke_rad,
        actual_A_directed_stroke_rad=total_a,
        actual_B_directed_stroke_rad=total_b,
        declared_motion_completed=bool(stroke_complete),
        net_progress_ratio=net_ratio,
        response_supported_bins=good, total_bins=count,
        response_supported_fraction=good / count,
        resolved_reverse_bins=resolved_reverse,
        unresolved_negative_bins=unresolved_negative,
        trajectory_response=("passed" if response_ok else "failed") if observed else "inconclusive",
        free_leg_qualified=qualified,
        status=("passed" if qualified else "failed") if observed and stroke_complete else "not_covered",
        details=details, hardware_admission=False,
        lightness_qualified=False, full_usability_qualified=False,
        scope="Prospective engineering trajectory observation at native resolution; "
              "legitimate pauses scored by response error, all bins retained. "
              "No calibrated motion precision, constant-speed, hand-effort, "
              "or whole-system qualification implied.")
