"""Supplement saved contact-release evidence with directional persistence.

No hardware I/O and no change to the original protocol or acceptance scores.
Acquisition windows classify motion; an optional arrival cutoff restricts the
same analysis to evidence already available to the recorder. Neither proves
the future velocity, physical contact, or a supervisor's real-time deadline.
"""
import math

from contact_release_trigger import POSITION_BIN


def window(rows, stamp, duration, direction, *, causal=False):
    if (not all(math.isfinite(v) for v in (stamp, duration)) or
            duration < .020 or direction not in (-1, 1)):
        raise ValueError('Invalid motion window')
    chosen = [r for r in rows if stamp-duration <= r['receive_time'] < stamp and
              (not causal or r['host_time'] <= stamp)]
    if len(chosen) < 5:
        raise ValueError('Insufficient motion samples')
    if (chosen[0]['receive_time'] >= stamp-duration+.005 or
            stamp-chosen[-1]['receive_time'] >= .005):
        raise ValueError('Motion endpoints lack fresh coverage')
    for r in chosen:
        if (not all(math.isfinite(r[k]) for k in ('receive_time', 'host_time', 'position')) or
                r['host_time'] < r['receive_time'] or
                r['absolute_position_valid'] is not True):
            raise ValueError('Invalid motion packet')
    for a, b in zip(chosen, chosen[1:]):
        if (b['feedback_count'] != a['feedback_count']+1 or
                not 0 < b['receive_time']-a['receive_time'] < .020):
            raise ValueError('Motion packet gap or order violation')
    q = [direction*r['position'] for r in chosen]
    increments = [b-a for a, b in zip(q, q[1:])]
    forward = sum(max(0., d) for d in increments)
    reverse = sum(max(0., -d) for d in increments)
    delta = q[-1]-q[0]
    return dict(samples=len(chosen), first_sequence=chosen[0]['feedback_count'],
                last_sequence=chosen[-1]['feedback_count'],
                first_receive_time=chosen[0]['receive_time'],
                last_receive_time=chosen[-1]['receive_time'],
                directed_net_mrad=delta*1000,
                directed_net_bins=delta/POSITION_BIN,
                forward_path_bins=forward/POSITION_BIN,
                reverse_path_bins=reverse/POSITION_BIN,
                directed_path_efficiency=delta/(forward+reverse) if forward+reverse else 0.,
                all_target_active=all(r['target_active'] is True for r in chosen),
                causal_to_recorder=causal)


def classify(samples, stamp, face, *, causal=False):
    if face not in ('lower', 'upper'):
        raise ValueError('Mapped face required')
    sign = 1 if face == 'lower' else -1
    windows = {str(dt): {str(axis): window(samples[axis], stamp, dt,
                sign if axis != 3 else -sign, causal=causal)
                for axis in (1, 2, 3)} for dt in (.020, .050, .100, .200)}
    # This is an evidence sensitivity grid, not a selected hardware trigger.
    candidates = []
    for recent_bins in (1, 2):
        for longer_bins in (2, 3, 5):
            passed = all(windows['0.02'][str(a)]['directed_net_bins'] >= recent_bins-1e-5 and
                         windows['0.1'][str(a)]['directed_net_bins'] >= longer_bins-1e-5
                         for a in (1, 2, 3))
            candidates.append(dict(recent20ms_bins=recent_bins,
                                   longer100ms_bins=longer_bins, passed=passed))
    return dict(stamp=stamp, face=face, windows=windows, candidates=candidates,
                original_protocol_reclassified=False, hardware_admission=False)
