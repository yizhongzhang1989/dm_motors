#!/usr/bin/env python3
"""Independently join broker recovery completions to raw native device status.

Inputs are closed private fixture records. These checks establish protocol and
state-machine behavior on independent simulated motors, not coupled hardware
braking performance or a physical monitor heartbeat implementation.
"""
import argparse
import hashlib
import json
from pathlib import Path

FD = 'fffffffffffffffd'
A_HOLD = '7fff7ff000333802'
C_BRAKE = '7fff7ff0000a4800'


def audit(directory):
    result = json.loads((directory / 'RESULT.json').read_text())
    assert result['completed'] and result['all_owned_exited'] and not result['hardware_admission']
    case = result['case']
    path = directory / case / 'records.jsonl'
    groups = {}
    with path.open() as f:
        for line in f:
            row = json.loads(line)
            if row['kind'] in ('tx_completed', 'raw_rx', 'finite_recovery', 'event'):
                groups.setdefault(row['kind'], []).append(row['value'])
    tx, rx, states = (groups[n] for n in ('tx_completed', 'raw_rx', 'finite_recovery'))
    recovery = [v for v in tx if v['origin'] == 3]
    for item in result['cleanup']:
        assert item['exited'] and item['process_absent'] and not Path('/proc', str(item['pid'])).exists()
    assert all(b['dispatch_id'] > a['dispatch_id'] for a, b in zip(tx, tx[1:]))
    allowed = {(1, A_HOLD), (3, C_BRAKE), (1, FD), (3, FD)}
    allowed.update((2047, f'{i:02x}00cc0000000000') for i in (1, 2, 3))
    for v in recovery:
        assert (v['frame']['can_id'], v['frame']['data']) in allowed
        assert v['active'] == (v['frame']['data'] in (A_HOLD, C_BRAKE))
        assert v['selected_steady'] <= v['send_started_steady'] <= v['send_completed_steady']
    fault = next(v['ns'] for v in groups['event'] if v['name'] == 'fault_trigger')
    shutdown = [v for v in tx if v['origin'] == 2 and v['send_completed_steady'] >= fault]
    assert shutdown and all(v['frame']['data'] == FD for v in shutdown)
    first_shutdown = min(v['send_completed_steady'] for v in shutdown)
    assert not any(v['send_completed_steady'] > first_shutdown for v in recovery)
    outcome = dict(case=case, passed=True, recovery_frames=len(recovery),
                   shutdown_frames=len(shutdown), no_recovery_after_shutdown=True,
                   all_private_children_reaped=True)
    if case in ('request', 'C_paused', 'owner_exit'):
        assert recovery
        done = next(v for v in states if v[3] == 7)
        started, c_brake, c_stop, a_stop = done[4:8]
        assert started >= fault and c_brake >= started
        assert 300_000_000 <= c_stop - c_brake < 310_000_000
        assert 5_000_000_000 <= a_stop - c_stop < 5_010_000_000
        assert all(v[4] == started for v in states if v[4])
        tail = [v for v in tx if recovery[0]['dispatch_id'] <= v['dispatch_id'] <= shutdown[0]['dispatch_id']]
        assert all(b['dispatch_id'] == a['dispatch_id'] + 1 for a, b in zip(tail, tail[1:]))
        assert all(v['origin'] == 3 for v in tail[:-1])
        holds = {}
        for axis, code, stop in ((1, A_HOLD, a_stop), (3, C_BRAKE, c_stop)):
            active = [v for v in recovery if v['frame']['can_id'] == axis and v['frame']['data'] == code]
            assert active and all(v['send_completed_steady'] < stop for v in active)
            assert any(v['frame']['can_id'] == axis and v['frame']['data'] == FD
                       and v['send_completed_steady'] == stop for v in recovery)
            stamps = [v['send_completed_steady'] for v in active] + [stop]
            holds[str(axis)] = dict(frames=len(active), maximum_interval_ms=max(b-a for a, b in zip(stamps, stamps[1:]))/1e6)
            enabled = [v for v in rx if v['axis'] == axis and c_brake <= v['ns'] < stop]
            assert enabled and all(v['status'] == 1 for v in enabled)
        native_tail = {}
        first_disabled = []
        for axis in (1, 2, 3):
            points = [v for v in rx if v['axis'] == axis and a_stop < v['ns'] <= done[2]]
            assert points
            first = next(i for i, v in enumerate(points) if v['status'] == 0)
            points = points[first:]
            assert all(v['status'] == 0 for v in points)
            gap = max(b['ns']-a['ns'] for a, b in zip(points, points[1:]))
            assert gap < 20_000_000 and 0 <= done[2]-points[-1]['ns'] < 20_000_000
            first_disabled.append(points[0]['ns'])
            native_tail[str(axis)] = dict(samples=len(points), maximum_gap_ms=gap/1e6)
        joint_span = (done[2]-max(first_disabled))/1e9
        assert joint_span >= 2.1
        assert all(v['status'] == 0 for v in rx if v['axis'] == 2 and started <= v['ns'] <= done[2])
        if case == 'C_paused':
            signals = [v for v in groups['event'] if v['name'] == 'owned_signal' and v['role'] == 'C']
            assert any(v['signal'] == 19 for v in signals)
            # The runner separately checks /proc state before resuming at teardown.
            assert result['checks']['disabled_while_C_paused']
        outcome.update(c_brake_ms=(c_stop-c_brake)/1e6, a_hold_ms=(a_stop-c_stop)/1e6,
                       joint_disabled_span_s=joint_span, holds=holds, native_tail=native_tail,
                       contiguous_recovery_dispatches=True)
    else:
        for axis in (1, 2, 3):
            stop = min(v['send_completed_steady'] for v in shutdown if v['frame']['can_id'] == axis)
            assert any(v['axis'] == axis and v['status'] == 0 and v['ns'] > stop for v in rx)
        if case == 'native_limit':
            assert not recovery
            assert any(v['name'] == 'native_position_limit_injection' for v in groups['event'])
        outcome['hard_stop_native_confirmed'] = True
    outcome['records'] = dict(path=str(path.resolve()), sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    outcome['auditor'] = dict(path=str(Path(__file__).resolve()), sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    return outcome


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = audit(args.directory)
    with args.output.open('x') as f:
        json.dump(result, f, indent=2)
        f.write('\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
