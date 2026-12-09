"""Join positive P82 source history and contact continuity on audited samples.

Offline only. The caller must pin the recording, independent reference, current
epoch, held result and supplied scorers before asserting their provenance.
This join does not qualify a release, a complete cycle, or hardware admission.
"""
import math

import numpy as np

from loaded_contact_tail import assess as assess_tail

BIN = 25 / 65535
FACE = -328.99126610741183


def assess(samples, wire, *, go, removal_time, hold_window, expected_codes,
           offsets, reference, epoch_record, output_region,
           source_history_assess, mean_load_assess,
           held_contact_verified=False, raw_context_verified=False):
    if any(type(x) is not bool for x in
           (held_contact_verified, raw_context_verified)):
        raise ValueError('Explicit provenance and held qualification required')
    if (not all(math.isfinite(x) for x in (go, removal_time))
            or removal_time <= go + 6
            or reference['axis'] != 2 or reference['pmax'] != 12.5
            or reference['loading_direction'] != 1
            or reference['fixture_face'] != FACE
            or not epoch_record['passed']
            or not epoch_record['before_any_physical_GO']
            or not epoch_record['current_absolute_to_native_verified']):
        raise ValueError('Audited positive reference and current native epoch required')
    ep = epoch_record['epoch']
    if ep['axis'] != 2 or ep['pmax'] != 12.5:
        raise ValueError('B native register epoch required')
    registered_offset = ep['register80'] - (ep['native_anchor_code'] * BIN - 12.5)
    if (abs(registered_offset - epoch_record['current_offset']) > 1e-10
            or abs(registered_offset - offsets['2']) > 1e-10):
        raise ValueError('Active raw/typed offset differs from registered epoch')
    if (type(expected_codes) is not tuple or len(expected_codes) != 5
            or expected_codes[1:] != (2047, 82, 1638, 2047)):
        raise ValueError('Current positive P82/D1638 held source required')

    c_commands, b_targets = [], []
    for row in wire:
        if row['kind'] != 'TX' or row['can_id'] not in (2, 3):
            continue
        stamp = row['received_steady'] * 1e-9
        if not go <= stamp < removal_time:
            continue
        if (row['length'] != 8
                or any(row[k] for k in ('fd', 'error', 'extended', 'rtr'))):
            raise ValueError('Classical raw motor command required')
        data = bytes.fromhex(row['data_hex'])
        if len(data) != 8 or data[:7] == bytes([255] * 7):
            raise ValueError('Unexpected management frame before loaded removal')
        codes = ((data[0] << 8) | data[1],
                 (data[2] << 4) | (data[3] >> 4),
                 ((data[3] & 15) << 8) | data[4],
                 (data[5] << 4) | (data[6] >> 4),
                 ((data[6] & 15) << 8) | data[7])
        if row['can_id'] == 3 and stamp >= go + 6:
            c_commands.append((stamp, codes))
        if row['can_id'] == 2:
            if codes[2] != 0:
                raise ValueError('B position clamp is incompatible with load assay')
            b_targets.append((stamp, codes[1]*100/4095-50,
                              codes[3]*5/4095, codes[4]*20/4095-10))
    source = source_history_assess(
        c_commands, hold_start=go+6, removal_time=removal_time,
        expected_codes=expected_codes, raw_context_verified=raw_context_verified)
    series = {}
    for axis, name in enumerate('ABC', 1):
        native = np.asarray(samples[str(axis)])[:, :2].copy()
        native[:, 1] += offsets[str(axis)]
        series['native_' + name] = native
        series['output_' + name] = samples['output' + str(axis)]
    series['B_reported'] = np.asarray(samples['2'])[:, [0, 3]]
    # The historic absolute band belongs to its own register epoch. Transfer
    # its native-code lower bound, never fit a new boundary to this capture.
    code_lower = ((reference['absolute_region'][0]
                   - reference['native_to_absolute_offset'] + 12.5) / BIN)
    native_lower = code_lower * BIN - 12.5 + registered_offset
    tail = assess_tail(
        series, np.asarray(b_targets),
        hold_window=tuple(go+x for x in hold_window), removal_time=removal_time,
        native_B_lower=native_lower, output_B_lower=output_region[0],
        mean_load_assess=mean_load_assess,
        held_contact_verified=held_contact_verified,
        raw_context_verified=raw_context_verified,
        loaded_source_verified=source['passed'])
    return dict(passed=bool(source['passed'] and tail['passed']),
                loaded_source=source, loaded_contact_tail=tail,
                registered_offset=registered_offset,
                native_reference_code_lower=code_lower,
                current_native_B_lower=native_lower,
                independent_output_B_lower=output_region[0],
                actual_B_command_rows=len(b_targets),
                release_qualified=False, complete_cycle_credit=0,
                hardware_admission=False)
