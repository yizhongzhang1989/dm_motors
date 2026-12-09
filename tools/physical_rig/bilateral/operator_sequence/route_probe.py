"""Plan only retained B routes from supplied measured coordinates; no I/O."""
import json
import sys
from positioning_route import LOWER, UPPER, predict


def choose(mode, absolute, native):
    # These are the retained main entry corridors. Every live stage rechecks.
    if mode == 'contact-negative':
        if LOWER + .019 <= absolute <= LOWER + .026:
            return []
        groups = ['negative_outward_reentry', 'negative_short_reentry', 'negative_reentries']
    elif mode == 'contact-positive':
        if UPPER - .205 <= absolute <= UPPER - .195:
            return []
        groups = ['positive_reentries', 'positive_loaded_egress',
                  'positive_mid_outward200', 'positive_return']
    elif mode == 'loaded-positive':
        if UPPER - .026 <= absolute <= UPPER - .022:
            return []
        groups = ['held_outward24', 'held_inward24']
    else:
        raise ValueError('Unsupported current finite source mode')
    accepted = []
    for group in groups:
        try:
            accepted.append(predict(group, absolute, native))
        except ValueError:
            continue
    if accepted:
        return [min(accepted, key=lambda row: len(row['steps']))]
    if mode == 'contact-negative':
        prefix = predict('cross_prefix', absolute, native)
        near = predict('cross_near', prefix['predicted_terminal_absolute'],
                       prefix['predicted_terminal_native'])
        return [prefix, near]
    raise ValueError('No retained route covers the measured entry for this mode')


if __name__ == '__main__':
    value = json.load(sys.stdin)
    print(json.dumps(choose(value['mode'], value['absolute'], value['native']), allow_nan=False))
