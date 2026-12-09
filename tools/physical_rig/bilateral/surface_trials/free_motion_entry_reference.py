"""Current reference stability plus the already qualified local geometry checks.

The caller must supply the original collector's validated raw trace and fresh
all-disabled snapshot. No I/O, coordinate rebasing, enable or new tolerance.
Historical native80 origins are retained as diagnostics, not a current pose.
"""
import math
from positive_departure_free_startup_geometry import check
from bilateral_free_disabled_recovery import PORTS, decode_disabled


def summarize_current_geometry(rows, historical_origins, snapshot, wire, original_summarize):
    if set(historical_origins) != {1, 3} or len(rows) != 32:
        raise ValueError('Exactly32 paired rows and original A/C metadata required')
    for axis, port in PORTS.items():
        state = snapshot[port]['state']
        if (state['phase'] != 0 or state['status'] != 0 or state['mode'] != 1
                or state['target_active'] or state['active_source']
                or state['host_fault'] or state['device_fault']):
            raise ValueError('Fresh disabled snapshot required')
    native = []
    # The original collector validates flags, channel, frame length and
    # allowed wire categories before storing this compact trace format.
    for row in wire:
        if row['kind'] != 'RX' or row['id'] != 0:
            continue
        data = bytes(row['data'])
        if len(data) != 8:
            raise ValueError('Invalid stored raw frame length')
        if data[1] == 0 and data[2] in (0x33, 0x55, 0xAA):
            continue
        normalized = dict(kind='RX', id=0, ns=row['ns'], data=data.hex(),
                          length=8, channel=0, fd=False, brs=False,
                          extended=False, rtr=False, error=False)
        decode_disabled(normalized)
        native.append(normalized)
    if {decode_disabled(v)['axis'] for v in native} != {1, 2, 3}:
        raise ValueError('All three raw disabled axes required')
    current = {}
    geometry = []
    for index, row in enumerate(rows):
        if row['index'] != index or set(row['axes']) != {'1', '3'}:
            raise ValueError('Ordered paired A/C reference required')
        for axis in (1, 3):
            ar = row['axes'][str(axis)]
            operations = ar['operations']
            if [v['address'] for v in operations] != [80, 81]:
                raise ValueError('Exact paired80/81 reads required')
            joins = [v for v in ar['raw_joins'] if v['address'] == 80]
            if len(joins) != 1 or not joins[0]['tx'] < joins[0]['rx']:
                raise ValueError('Unique ordered native80 raw join required')
            value = operations[0]['value']
            if not math.isfinite(value):
                raise ValueError('Finite native80 required')
            geometry.append(check(axis, value, joins[0]['rx'], native, snapshot))
            if index == 0:
                current[axis] = value
    # Original function still verifies exact float32 readback, unique IDs,
    # native80 span/origin one-bin limits, output81 stability and tolerance.
    summary = original_summarize(rows, current)
    summary['current_native80_origins'] = current
    summary['historical_native80_origins'] = historical_origins
    summary['historical_native80_max_difference'] = {
        str(axis): max(abs(r['axes'][str(axis)]['operations'][0]['value']
                           - historical_origins[axis]) for r in rows)
        for axis in (1, 3)}
    summary['current_geometry_checks'] = geometry
    summary['reference_scope'] = ('Current first read anchors stability only; '
        'all32 paired readings also satisfy unchanged startup geometry. '
        'Output81 entry reference and tolerance remain original. '
        'No encoder zero or hardware coordinate changed.')
    return summary
