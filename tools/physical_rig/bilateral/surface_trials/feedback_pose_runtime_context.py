"""Immutable pose preparation inputs; loading this module never touches ROS."""
import csv
import math

PROFILE_ID = 'feedback_pose_prepare7_v1'
BIN = 25/65535


def profile():
    from unloaded_runtime_context import read, checked, environment_reference
    p = read(environment_reference('PROFILE'))
    if (p.get('schema') != 1 or p.get('profile_id') != PROFILE_ID or p.get('role') != 'passive'
            or p.get('hardware_admission') is not False):
        raise ValueError('Exact passive pose preparation profile required')
    if type(p['anchor']) is not int or not 0 < p['anchor'] < 65535:
        raise ValueError('Actual interior native C anchor required')
    origins = p['original_native']
    if set(origins) != {'1', '3'} or not all(type(q) in (int, float) and math.isfinite(q) for q in origins.values()):
        raise ValueError('Finite original A/C references required')
    baseline = read(p['provenance']['passive'])
    if baseline.get('baseline_eligible') is not True:
        raise ValueError('Valid complete passive measurement required before preparation')
    if origins != {a: baseline['pose_return']['axes'][a]['initial_native_median'] for a in ('1', '3')}:
        raise ValueError('Pose preparation replaced the original passive references')
    bundle = read(p['source_bundle'])
    if bundle.get('source_component_qualified') is not True or read(bundle['interface_qualification']).get('passed') is not True:
        raise ValueError('Source advance interface is unqualified')
    for key in ('source_binary', 'source_cpp', 'control_header', 'raw_header', 'plan_header', 'build', 'build_info', 'interface_qualification'):
        checked(bundle[key])
    info = read(bundle['build_info'])
    if info['source_sha256'] != bundle['source_cpp']['sha256'] or info['feedback_pose_header_sha256'] != bundle['control_header']['sha256']:
        raise ValueError('Pose runtime source/build identity differs')
    rows = list(csv.DictReader(checked(p['plan']).decode().splitlines()))
    center = -12.5+(p['anchor']+.5)*BIN
    if len(rows) != 3501 or any(float(r['time']) != i/500. or r['axis'] != '3'
            or [float(r[k]) for k in ('position', 'velocity', 'kp', 'kd', 'torque')]
            != [center, 0., 82.5*500/4095, 2457.5*5/4095, 0.] for i, r in enumerate(rows)):
        raise ValueError('Exact C-only seven-second placeholder plan required')
    return p
