"""Check a frozen C plan against the actual passive supervisor before launch.

No ROS, enable, register, or hardware I/O. This catches a stale FIRST/code in
c26_base even when the generic envelope tests use the new selection's anchor.
It checks input integration only; event/stop proofs and physics remain separate.
"""
import argparse
import csv
import hashlib
import importlib
import json
from pathlib import Path
import sys


def require(condition, message):
    if not condition:
        raise ValueError(message)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def check(directory, selection_path, selection_sha):
    require(sha(selection_path) == selection_sha, 'Selection hash mismatch')
    selected = json.loads(selection_path.read_text())
    for line in (directory / 'SOURCE-SHA256.txt').read_text().splitlines():
        digest, relative = line.split('  ', 1)
        require(sha(directory / relative) == digest, 'Supervisor source changed')
    plan = Path(selected['plan']['path'])
    require(sha(plan) == selected['plan']['sha256'], 'Selected plan changed')
    rows = list(csv.DictReader(plan.open()))
    require(len(rows) == 13001, 'Expected one fixed 26 s, 500 Hz plan')
    sys.path.insert(0, str(directory))
    base = importlib.import_module('c26_base')
    contract = importlib.import_module('trial_contract')
    proof_type = importlib.import_module('c26_contract').C26Proof
    require(Path(base.__file__).resolve().parent == directory.resolve(),
            'A different supervisor module was imported')
    require(contract.MODEL_SELECTION_SHA == selection_sha and
            contract.PLAN_SHA == selected['plan']['sha256'], 'Contract pins differ')
    for key in ('stiffness', 'local_damping', 'coupling_damping',
                'spring_high_frequency_ratio', 'spring_transition_time'):
        require(contract.FIXED[key] == selected['settings'][key], 'Gain binding differs: ' + key)
    fields = ('position', 'velocity', 'kp', 'kd', 'torque')

    def target(row):
        return dict(mode=1, **{key: float(row[key]) for key in fields})

    def codes(t):
        return (int((t['position'] + 12.5) * 65535 / 25),
                int((t['velocity'] + 50) * 4095 / 100),
                int(t['kp'] * 4095 / 500), int(t['kd'] * 4095 / 5),
                int((t['torque'] + 10) * 4095 / 20))

    first = target(rows[0])
    require(first == base.FIRST, 'Selected first request differs from c26_base.FIRST')
    require(codes(first) == base.FIRST_CODES, 'Selected first tuple differs from FIRST_CODES')
    identities = {a: dict(motor_id=a, master_id=0, mode=1, simulated=False,
                         direction=1., software_offset=0., pmax=12.5, vmax=50., tmax=10.)
                  for a in (1, 2, 3)}

    def new_proof():
        return proof_type('binding_AB', 'binding_C', identities, 7, 0.,
                          {1: dict(position=8., tolerance=.0003),
                           3: dict(position=first['position'], tolerance=.0003)},
                          release_face='lower')

    def publication(t, sequence):
        return dict(header=dict(stamp=dict(sec=1, nanosec=0)), client_id='binding_C',
                    request_id=sequence, sequence=sequence, valid_for=.05,
                    hold_until_lease_expiry=False, token='', target=t)

    def frame(t, now):
        p, v, kp, kd, ff = codes(t)
        return dict(can_id=3, received_steady=round(now * 1e9), length=8,
                    data=[p >> 8, p & 255, v >> 4, ((v & 15) << 4) | (kp >> 8),
                          kp & 255, kd >> 4, ((kd & 15) << 4) | (ff >> 8), ff & 255],
                    fd=False, error=False, extended=False, rtr=False)

    discovery = new_proof()
    discovery.target(3, publication(first, 1), 1.)
    require(discovery.failure is None, 'Selected discovery rejected: ' + str(discovery.failure))
    proof = new_proof()
    # Envelope-only replay: no START, synthetic phase fences, no moving-event claim.
    proof.enable_fence, proof.arm_fence = .5, .6
    for i, row in enumerate(rows):
        t, now = target(row), 1. + i * .002
        proof.target(3, publication(t, i + 3), now)
        proof.wire(frame(t, now), now + .0001)
        require(proof.failure is None, 'Selected row rejected: ' + str((i, proof.failure)))
    rejected = 0
    for offset in (-1, 1):
        bad = dict(first, position=first['position'] + offset * 25 / 65535)
        p = new_proof()
        p.target(3, publication(bad, 1), 1.)
        require(p.failure is not None, 'Adjacent target anchor accepted')
        p = new_proof()
        p.enable_fence, p.arm_fence = .5, .6
        p.wire(frame(bad, 1.), 1.0001)
        require(p.failure is not None, 'Adjacent wire anchor accepted')
        rejected += 2
    return dict(passed=True, rows_checked=len(rows), adjacent_rejections=rejected,
                C_position_code=base.FIRST_CODES[0], selection_sha256=selection_sha,
                supervisor_index_sha256=sha(directory / 'SOURCE-SHA256.txt'),
                scope='Actual selected requests and floor-coded tuples through real passive proof; no hardware/event/physics qualification')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('supervisor', type=Path)
    parser.add_argument('selection', type=Path)
    parser.add_argument('selection_sha256')
    args = parser.parse_args()
    print(json.dumps(check(args.supervisor, args.selection, args.selection_sha256)))
