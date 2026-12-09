"""Offline native-code release observation with explicit bracket witnesses.

All returned values are past-code holds. A future equal-code endpoint can
qualify an otherwise asynchronous observation; it never supplies a new value.
This is saved-data evidence, never an online feedback freshness exemption.
"""
import numpy as np

VERSION = 'native_received_code_bracket_witness_v1'
QUANTUM = 25.0 / 65535
MAXIMUM_GAP = .020
MAXIMUM_PAIR_SKEW = .005
# Existing arithmetic comparison tolerance, only for decoding consistency.
# This is not a new uncertainty margin or an acceptance threshold increase.
DECODE_EPSILON = 1e-12


def align(streams, origin, end):
    """Return the full event grid, code-relative positions, and coverage audit.

    Each stream contains (raw receive time in seconds, decoded native radians).
    Original bracketing samples remain mandatory even though the next sample
    never supplies the value at an earlier time. No extrapolation or gap repair.
    """
    if set(streams) != {'A', 'B'}:
        raise ValueError('Exactly two native streams required')
    if not np.isfinite(origin) or not np.isfinite(end) or end - origin != 5.0:
        raise ValueError('Exactly the declared five-second observation required')
    parts, codes = {}, {}
    for axis, values in streams.items():
        x = np.asarray(values, dtype=float)
        if (x.ndim != 2 or x.shape[1] != 2 or len(x) < 3
                or not np.all(np.isfinite(x)) or np.any(np.diff(x[:, 0]) <= 0)):
            raise ValueError('Finite increasing original native samples required')
        start = np.searchsorted(x[:, 0], origin, side='right') - 1
        stop = np.searchsorted(x[:, 0], end, side='left')
        if start < 0 or stop >= len(x):
            raise ValueError('Missing original endpoint bracket')
        part = x[start:stop + 1]
        if len(part) < 3 or np.max(np.diff(part[:, 0])) >= MAXIMUM_GAP:
            raise ValueError('Native source gap reaches twenty milliseconds')
        decoded = np.rint((part[:, 1] + 12.5) / QUANTUM)
        if (np.any(decoded < 0) or np.any(decoded > 65535)
                or np.max(abs(part[:, 1] - (decoded * QUANTUM - 12.5))) > DECODE_EPSILON):
            raise ValueError('Positions are not original decoded native codes')
        codes[axis] = decoded.astype(np.int64)
        if np.any(abs(np.diff(codes[axis])) >= 32768):
            raise ValueError('Native wrap requires a separately verified epoch')
        parts[axis] = part
    grid = np.unique(np.concatenate(([origin, end], *[
        x[(x[:, 0] > origin) & (x[:, 0] < end), 0] for x in parts.values()])))
    positions, stamps, axes = {}, {}, {}
    for axis, part in parts.items():
        indices = np.searchsorted(part[:, 0], grid, side='right') - 1
        stamps[axis] = part[indices, 0]
        ages = grid - stamps[axis]
        if np.any(ages < 0) or np.max(ages) >= MAXIMUM_GAP:
            raise ValueError('Noncausal or stale native observation')
        selected = codes[axis][indices]
        # Integer subtraction before scaling avoids large-coordinate roundoff.
        positions[axis] = (selected - selected[0]) * QUANTUM
        event_mask = (part[:, 0] >= origin) & (part[:, 0] <= end)
        event_indices = np.searchsorted(grid, part[event_mask, 0])
        if not np.array_equal(selected[event_indices], codes[axis][event_mask]):
            raise ValueError('An original sample event was lost')
        axes[axis] = dict(original_window_events=int(sum(event_mask)),
                          original_bracket_start=float(part[0, 0]),
                          original_bracket_end=float(part[-1, 0]),
                          maximum_gap_s=float(max(np.diff(part[:, 0]))),
                          maximum_feedback_age_s=float(max(ages)),
                          all_original_events_retained=True)
    skew = float(max(abs(stamps['A'] - stamps['B'])))
    witnesses = []
    for event in np.flatnonzero(abs(stamps['A'] - stamps['B']) > MAXIMUM_PAIR_SKEW):
        older, newer = ('A', 'B') if stamps['A'][event] < stamps['B'][event] else ('B', 'A')
        part = parts[older]
        index = int(np.searchsorted(part[:, 0], grid[event], side='right') - 1)
        following = index + 1
        if following >= len(part):
            raise ValueError('Missing following original code witness')
        witness_time = float(part[following, 0])
        if (codes[older][index] != codes[older][following]
                or witness_time - grid[event] > MAXIMUM_PAIR_SKEW
                or abs(witness_time - stamps[newer][event]) > MAXIMUM_PAIR_SKEW):
            raise ValueError('Asynchronous native code lacks equal coherent bracket witness')
        witnesses.append(dict(time=float(grid[event]), axis=older,
                              preceding_time=float(part[index, 0]),
                              following_time=witness_time,
                              other_axis_time=float(stamps[newer][event]),
                              native_code=int(codes[older][index]),
                              positions_unchanged=True))
    return grid, positions, dict(version=VERSION, origin=float(origin), end=float(end),
                                samples=len(grid), axes=axes, maximum_pair_skew_s=skew,
                                future_sample_values_used=False,
                                future_samples_used_for_qualification=bool(witnesses),
                                bracket_witnesses=witnesses,
                                online_feedback_exemption=False,
                                physical_simultaneity_claimed=False,
                                hardware_admission=False, historical_qualification_credit=False)
