"""Compare the simulation detector against Python and saved packet witnesses."""
import argparse
import json
import subprocess
from pathlib import Path

from contact_release_trigger import MovingUnloadTrigger, Observation, POSITION_BIN
from large_release_measure import checked_json, ref


def compare(binary, go, face, rows):
    detector = MovingUnloadTrigger(go, face)
    expected = None
    failed = False
    try:
        for row in rows:
            expected = detector.observe(row)
            if expected is not None:
                break
    except ValueError:
        failed = True
    data = ''.join(f'{r.axis} {r.sequence} {r.receive_time!r} {r.arrival_time!r} '
                   f'{r.position!r} {int(r.absolute_valid)} {int(r.target_active)}\n' for r in rows)
    run = subprocess.run([str(binary), repr(go), face], input=data, text=True,
                         capture_output=True, timeout=15)
    assert run.returncode == (2 if failed else 0), (run.stderr, failed)
    actual = None
    if not failed and run.stdout.strip() != 'none':
        fields = list(map(float, run.stdout.split()))
        assert len(fields) == 18
        actual = dict(host_time=fields[0], relative_time=fields[1], clearance_mrad=fields[2], axes={})
        for axis in (1, 2, 3):
            n, delta, age, count, host = fields[3+(axis-1)*5:3+axis*5]
            actual['axes'][str(axis)] = dict(samples=int(n), delta_mrad=delta,
                last_age_ms=age, last_feedback_count=int(count), latest_host_time=host)
        assert actual == expected, (actual, expected)
    else:
        assert failed or expected is None
    return dict(rejected=failed, first_event=actual)


def synthetic():
    for face in ('lower', 'upper'):
        direction = 1 if face == 'lower' else -1
        bound = -334.6786850441074 if face == 'lower' else -328.99126610741183
        rows = [Observation(2, 99, 7., 7., bound, True, True)]
        for i in range(11):
            t = 8. + .002*i
            for axis in (1, 2, 3):
                p = (bound if axis == 2 else 5.) + direction*(3+i/5)*POSITION_BIN*(1 if axis != 3 else -1)
                rows.append(Observation(axis, 100+i, t, t+.0001, p, True, True))
        yield face+'-motion', face, rows
        yield face+'-no-near-face', face, rows[1:]
        yield face+'-repeated-sequence', face, rows[:3]+[rows[2]]+rows[3:]
        altered = list(rows)
        r = altered[5]
        altered[5] = Observation(r.axis, r.sequence, r.receive_time, r.receive_time-.001,
                                r.position, r.absolute_valid, r.target_active)
        yield face+'-future-acquisition', face, altered
        yield face+'-inactive', face, [Observation(r.axis,r.sequence,r.receive_time,r.arrival_time,
            r.position,r.absolute_valid,False) for r in rows]
        yield face+'-stationary', face, [Observation(r.axis,r.sequence,r.receive_time,r.arrival_time,
            bound if r.axis == 2 else 5.,r.absolute_valid,r.target_active) for r in rows]


def main():
    p = argparse.ArgumentParser()
    p.add_argument('binary', type=Path)
    p.add_argument('output', type=Path)
    p.add_argument('reviews', nargs='+', type=Path)
    a = p.parse_args()
    cases = []
    for path in a.reviews:
        review = checked_json(ref(path))
        previous = checked_json(review['actual'])
        assert ref(review['feedback']['path']) == review['feedback']
        records = sorted(map(json.loads, Path(review['feedback']['path']).open()), key=lambda r:r['host_time'])
        rows = [Observation(r['axis'],r['feedback_count'],r['receive_time'],r['host_time'],
            r['position'],r['absolute_position_valid'],r['target_active']) for r in records]
        result = compare(a.binary, previous['start'], review['face'], rows)
        assert result['first_event'] == review['recorder_causal_scan']['clusters'][0]['first']
        cases.append(dict(review=ref(path), **result))
    checks = [dict(name=name, **compare(a.binary,0.,face,rows)) for name,face,rows in synthetic()]
    assert all(c['first_event'] is not None for c in checks if c['name'].endswith('-motion'))
    with a.output.open('x') as f:
        json.dump(dict(binary=ref(a.binary), script=ref(__file__),
            header=ref(Path(__file__).with_name('contact_motion_detector.hpp')),
            python=ref(Path(__file__).with_name('contact_release_trigger.py')),
            historical=cases,synthetic=checks,hardware_admission=False), f, indent=2, allow_nan=False)
    print(f'{len(cases)} historical exact matches; {len(checks)} synthetic parity cases')


if __name__ == '__main__':
    main()
