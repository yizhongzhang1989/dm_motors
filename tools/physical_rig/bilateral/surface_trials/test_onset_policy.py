"""Replay frozen model observations through the deployment ABI, without I/O."""
import csv
import ctypes as C
from dataclasses import astuple
import hashlib
import json
from pathlib import Path
import sys
from onset_policy import Policy


def load(path):
    return json.loads(Path(path).read_text())


def rejects(action, text):
    try:
        action()
    except (ValueError, RuntimeError) as error:
        assert text in str(error), repr(error)
    else:
        raise AssertionError('Expected rejection: ' + text)


def main():
    binary, digest, manifest, output = sys.argv[1:]
    rows = []
    for folder in load(manifest)['cases']:
        folder = Path(folder)
        cfg, result = load(folder/'case.json'), load(folder/'RESULT.json')
        assert cfg['profile'] == 'historical_491_128'
        axis = cfg.get('onset_axis', 3)
        period = 25*65536/65535
        native = (cfg['origins'][0 if axis == 1 else 1]+12.5) % period - 12.5
        baseline = int((native+12.5)*65535/25)*25/65535-12.5
        c_native = (cfg['origins'][1]+12.5) % period - 12.5
        c_baseline = int((c_native+12.5)*65535/25)*25/65535-12.5
        with (folder/'commands.csv').open() as f:
            commands = list(csv.DictReader(f))
        with (folder/'codes.csv').open() as f:
            codes = list(csv.DictReader(f))
        assert len(commands) == len(codes)
        with Policy(binary, digest, result['source_start'], baseline, cfg['direction'], axis=axis) as p:
            for row, wire in zip(commands, codes):
                # The C++ model increments the sample counter at 500 Hz.
                sequence = round(float(row['feedback_sample'])/.002)+1
                observation = (float(row['feedback_arrived']), sequence,
                               float(row['q']), float(row['v']))
                if axis == 1:
                    receive = float(wire['a_receive'])
                    delay = cfg.get('a_feedback_delay_ticks', cfg['feedback_delay_ticks']) / 32000
                    sequence = round((receive-delay)/.002)+1
                    observation = (receive, sequence, float(wire['a_q']), float(wire['a_v']))
                p.observe(*observation)
                p.observe(*observation)  # repeated polling must be inert
                if cfg.get('c_travel_reserve', False) and abs(float(row['q'])-c_baseline) >= .006:
                    p.brake_for_travel_reserve()
                t = p.at(int(row['source_tick']))
                expected = tuple(int(row[x]) for x in ('phase', 'code')) + (
                    int(wire['ckd']), int(row['reason']), int(wire['cvcode']),
                    int(wire['avcode']), int(wire['akd']), int(wire['atcode']))
                assert astuple(t) == expected, (folder, row, t)
                for target_axis, prefix in [(1, 'a'), (3, 'c')]:
                    target = t.parameters(target_axis)
                    assert target['mode'] == 1 and target['position'] == target['kp'] == 0.
                    assert int((target['velocity']+50)*4095/100) == int(wire[prefix+'vcode'])
                    assert int(target['kd']*4095/5) == int(wire[prefix+'kd'])
                    if target_axis == 3:
                        assert int((target['torque']+10)*4095/20) == int(wire['ctcode'])
                    else:
                        assert target['torque'] == int(wire['atcode'])*20/4095-10
            if result['nominal_done']:
                t = p.at(len(commands))
                assert t.phase == 3 and t.reason == result['reason']
        rows.append(dict(folder=str(folder),frames=len(commands),done=result['nominal_done']))
    rejects(lambda: Policy(binary, '0'*64, 0., 0., 1), 'hash mismatch')
    rejects(lambda: Policy(binary, digest, 0., 0., True), 'Signed integer')
    rejects(lambda: Policy(binary, digest, 0., 0., 1, axis=True), 'observation axis')
    with Policy(binary, digest, 0., 0., 1) as p:
        rejects(p.brake_for_travel_reserve, 'requires opposed A')
        rejects(lambda: p.at(0), 'failed onset')
    rejects(lambda: Policy(binary, digest, float('nan'), 0., 1), 'finite origin')
    with Policy(binary, digest, 0., 0., 1) as p:
        p.observe(0., 1, 0., 0.)
        rejects(lambda: p.observe(0., 1, .1, 0.), 'changed payload')
        rejects(lambda: p.at(0), 'failed onset')
    with Policy(binary, digest, 0., 0., 1) as p:
        rejects(lambda: p.at(1), 'consecutive')
        rejects(lambda: p.at(0), 'failed onset')
    with Policy(binary, digest, 0., 0., -1) as p:
        rejects(lambda: p.observe(0., 2**64, 0., 0.), 'uint64')
        rejects(lambda: p.at(0), 'failed onset')
    with Policy(binary, digest, 0., 0., 1) as p:
        assert p._lib.onset_step(p._pointer, 0, C.POINTER(C.c_int32)(), 8) == -1
        assert p._lib.onset_step(p._pointer, 0, p._output, 8) == -1
    rejects(lambda: p.at(0), 'Closed')
    p.close()  # idempotent cleanup
    report = dict(passed=True,cases=rows,frames=sum(x['frames'] for x in rows),
                  binary=dict(path=binary,sha256=digest),
                  test_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  hardware_io=False)
    with Path(output).open('x') as f:
        json.dump(report, f, indent=2)
    print(json.dumps(dict(passed=True,cases=len(rows),frames=report['frames'])))


if __name__ == '__main__':
    main()
