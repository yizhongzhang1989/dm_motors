"""Exercise the selected nested C START proof before any hardware enable.

Synthetic preparation isolates protocol, direction, role and START construction.
It does not qualify the physical preparation, transport or release observation.
Run in a fresh process so all proof imports come from the supplied bundle.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys


def check(bundle, model_path):
    bundle, model_path = Path(bundle).resolve(), Path(model_path).resolve()
    if any(name in sys.modules for name in ('c26_contract', 'moving_unloaded_c_proof')):
        raise ValueError('A fresh process is required for the selected proof bundle')
    sys.path.insert(0, str(bundle))
    from c26_contract import C26Proof
    from trial_contract import PROTOCOL
    from ab_torque120dwell_envelope import C_RELEASE_DIRECTION
    from fixed_c_endpoint_proof import Registration, EndpointWitness
    from withdrawal_evidence_roles import MONITOR_ROLE, PARENT_ROLE, evidence_deadline
    model = json.loads(model_path.read_text())
    face = model['release']['face']
    direction = model['geometry']['source_direction_C']
    if PROTOCOL != model['release']['protocol'] or C_RELEASE_DIRECTION != direction:
        raise ValueError('Selected model and imported proof protocol/direction differ')
    if type(direction) is not int or direction not in (-1, 1):
        raise ValueError('Selected model needs an explicit signed C direction')
    roles = {}
    for role in (MONITOR_ROLE, PARENT_ROLE):
        reg = Registration(7, 1, 99_940_000_000, 100_000_000_000,
                           126_000_000_000, 'preflight_token', 'preflight_C',
                           model['plan']['sha256'])
        witness = EndpointWitness(reg, role)
        witness.status([1, 7, 1, 1, reg.start_ns, reg.endpoint_ns,
                        0, 0, 1, 99_950_000_000, 1, 0, 0], 99_951_000_000)
        proof = C26Proof('preflight_AB', 'preflight_C', {}, 7, 99.,
                        {a: dict(position=0., tolerance=25/65535) for a in (1, 3)},
                        release_face=face, evidence_role=role, endpoint_witness=witness)
        proof.arm_fence = 99.970
        proof.prepared_snapshot = {'synthetic_preflight_only': True}
        proof.milestone('C_START', 99.980,
                        dict(started=100., armed=99.970, observed=100.001,
                             scheduled_start_ns=reg.start_ns, go_ns=99_980_000_000))
        if (proof.plan_started != 100. or proof.plan_end != 126. or
                proof.binding.witness.detector.direction_c != direction or
                proof.binding.evidence_deadline != evidence_deadline(role) or
                proof.coverage()['qualified']):
            raise ValueError('Nested C START differs from the selected model or claims unobserved coverage')
        roles[role] = dict(start=proof.plan_started, end=proof.plan_end,
                           direction=direction, evidence_deadline=proof.evidence_deadline)
    def ref(path):
        return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    return dict(passed=True, model=ref(model_path), roles=roles,
                imported_bundle_files=[ref(p) for p in sorted(bundle.rglob('*.py'))],
                hardware_admission=False, synthetic_preparation=True,
                physical_preparation_qualified=False,
                scope='Actual selected nested START code; no ROS, motor commands or physical qualification.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--bundle', required=True)
    parser.add_argument('--model', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    result = check(args.bundle, args.model)
    Path(args.output).open('x').write(json.dumps(result, indent=2)+'\n')
    print(json.dumps(dict(passed=result['passed'], roles=result['roles'])))
