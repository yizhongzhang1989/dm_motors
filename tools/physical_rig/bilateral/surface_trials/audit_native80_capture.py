#!/usr/bin/env python3
"""Correlate a finite native80.jsonl capture with independent root CAN records.

This audit is not motion admission or a stiffness/force performance score.
Raw input uses the existing root schema: kind=TX/RX, observed_ns, ns, id,
length/channel/flags and hexadecimal data. Output81 is intentionally unsupported.
"""
import argparse
import hashlib
import json
from pathlib import Path
from native80_observation import Native80Guard, SCHEMA


def audit(observation_path, wire_path, source, epoch, retired_at):
    events = []
    for line in Path(observation_path).open():
        row = json.loads(line)
        if row.get('schema') != SCHEMA:
            raise ValueError('Explicit motor_native80_v1 recording required')
        events.append((round(row['observed_at'] * 1e9), 2, row))
    for line in Path(wire_path).open():
        row = json.loads(line)
        if row['kind'] not in ('TX', 'RX'):
            continue
        data = bytes.fromhex(row['data'])
        if len(data) == 8 and data[:3] == bytes([2, 0, 51]):
            events.append((row['observed_ns'], 0 if row['kind'] == 'TX' else 1, row))
    events.append((round(retired_at * 1e9), 3, None))
    events.sort(key=lambda event: (event[0], event[1]))
    guard = Native80Guard(source, epoch)
    for at, kind, row in events:
        if kind == 3:
            guard.retire(at / 1e9)
        elif kind == 2:
            guard.accept(row, at / 1e9)
        else:
            wire = {key: row[key] for key in
                    ['id', 'length', 'channel', 'fd', 'brs', 'extended', 'rtr', 'error', 'data', 'ns']}
            guard.accept_wire('tx' if kind == 0 else 'rx', wire, at)
    result = guard.finish(events[-1][0] / 1e9)
    if not result['valid_correlated']:
        raise ValueError('No valid independently correlated RID80 points')
    result['input_files'] = [dict(path=str(Path(p).resolve()),
                                 sha256=hashlib.sha256(Path(p).read_bytes()).hexdigest())
                             for p in (observation_path, wire_path)]
    result.update(source_id=source, bus_epoch=epoch, hardware_admission=False,
                  physical_performance_qualified=False)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--observations', type=Path, required=True)
    parser.add_argument('--wire', type=Path, required=True)
    parser.add_argument('--source', required=True)
    parser.add_argument('--epoch', type=int, required=True)
    parser.add_argument('--retired-at', type=float, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = audit(args.observations, args.wire, args.source, args.epoch, args.retired_at)
    with args.output.open('x') as out:
        json.dump(result, out, indent=2)
        out.write('\n')
    print(json.dumps({key: value for key, value in result.items() if key != 'pairs'}))


if __name__ == '__main__':
    main()
