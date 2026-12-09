"""Create immutable C-only preparation inputs; never enables or reads hardware."""
import csv
import math
from pathlib import Path
from build_unloaded_runtime import reference
from unloaded_runtime_context import read, checked
from prepare_unloaded_profile import put, validate_task_environment
from pose_prepared_pair_entry import verify_measurement, original_references
from free_burden_start_reverse26 import LOWER, UPPER
from feedback_pose_plan_preflight import validate

BIN = 25/65535


def profile(*, output, task_id, positions, natives, passive, cohort, source_bundle, parser,
            parameter_reference, software_fixture=False):
    baseline = read(passive) if software_fixture else verify_measurement(passive, cohort)[0]
    original = original_references(baseline)
    if (set(positions) != {1, 2, 3} or set(natives) != {1, 3}
            or not all(type(x) in (float, int) and math.isfinite(x) for x in [*positions.values(), *natives.values()])
            or not LOWER+.15+2*BIN <= positions[2] <= UPPER-.15-2*BIN
            or any(abs(natives[a]-original[str(a)]) > .02 for a in (1, 3))):
        raise ValueError('Pose entry exceeds original correction range or B reserve')
    anchor = round((natives[3]+12.5)/BIN)
    if not 0 < anchor < 65535 or abs(anchor*BIN-12.5-natives[3]) > 1e-9:
        raise ValueError('Actual native compact C code required')
    bundle = read(source_bundle)
    if bundle.get('source_component_qualified') is not True or read(parser)['source_bundle'] != source_bundle:
        raise ValueError('Qualified source and exact parser build required')
    checked(parameter_reference)
    root = Path(output); root.mkdir()
    path = root/'C-plan.csv'
    with path.open('x') as stream:
        writer = csv.writer(stream); writer.writerow(['time', 'axis', 'position', 'velocity', 'kp', 'kd', 'torque'])
        for i in range(3501):
            writer.writerow([i/500., 3, -12.5+(anchor+.5)*BIN, 0., 82.5*500/4095, 2457.5*5/4095, 0.])
    preflight = validate(reference(path), parser, root/'PARSER-EVIDENCE.json')
    value = dict(schema=1, profile_id='feedback_pose_prepare7_v1', role='passive', task_id=task_id,
        anchor=anchor, clearance=UPPER-positions[2], plan=reference(path), original_native=original,
        source_bundle=source_bundle, source_profile=reference(Path(__file__).with_name('feedback_pose_geometry.py')),
        source_geometry=reference(Path(__file__).with_name('feedback_pose_geometry.py')), parameter_reference=parameter_reference,
        parser_evidence=preflight, provenance=dict(passive=passive, paired_cohort=cohort, software_fixture=software_fixture),
        hardware_admission=False)
    result = put(root/'PROFILE.json', value)
    put(root/'RESTORATION-TASK.json', dict(passed=True, task_id=task_id, runtime_profile=result, selected_plan=value['plan'],
                                       role='passive', hardware_admission=False))
    return result


def specification(*, task, runtime, profile_ref, template, snapshot_ref, source_environment,
                  native_entry, output, session):
    task, runtime = Path(task), Path(runtime)
    p, c, snapshot = read(profile_ref), read(template), read(snapshot_ref)
    validate_task_environment(source_environment, profile_ref)
    c.pop('execution_review', None)
    if p['profile_id'] != 'feedback_pose_prepare7_v1' or p['role'] != 'passive':
        raise ValueError('Explicit independent pose task required')
    supervisor = runtime/'supervisor'
    c['software'] = {str(f.relative_to(supervisor)): reference(f) for f in sorted(supervisor.rglob('*.py'))}
    c.update(protocol=p['profile_id'], source_duration=7., runtime_profile=profile_ref, plan=p['plan'],
        original_native=p['original_native'], source_binary=read(p['source_bundle'])['source_binary'],
        source_environment=source_environment, raw_reader=reference(supervisor/'ac_raw_capture.py'),
        output=str(Path(output).resolve()), a_source=session+'_Aread', c_source=session+'_C',
        stop_sources=[session+'_Pstop', session+'_Mstop'], native_entry=native_entry)
    for key in ('source_binary', 'raw_rx', 'raw_tx', 'source_receiver_launcher'):
        checked(c[key])
    c['identities'] = {a: {k: snapshot['states'][a][k] for k in identity} for a, identity in c['identities'].items()}
    c['origins'] = {a: snapshot['states'][a]['position'] for a in ('1', '2', '3')}
    if any(abs(snapshot['states'][a]['native_position']-p['original_native'][a]) > .02 for a in ('1', '3')):
        raise ValueError('Actual pose task entry displaced beyond original range')
    bus = snapshot['bus']; tokens = dict(zip(bus['client_names'], bus['client_tokens']))
    c['bus_identity'] = dict(epoch=bus['epoch'], observer_dropped=bus['observer_dropped'], clients=[
        dict(axis=a, name=f'/motor_{a}/motor_controller', token=tokens[f'/motor_{a}/motor_controller']) for a in (1, 2, 3)])
    c['A_token'], c['C_token'] = [tokens[f'/motor_{a}/motor_controller'] for a in (1, 3)]
    old = snapshot['controllers']['legacy']
    c['legacy_witness'] = {k: old[k] for k in c['legacy_witness']}
    q = p['original_native']['3']
    c['c_position_codes'] = [math.ceil((q-.05+12.5)/BIN-.5), math.floor((q+.05+12.5)/BIN-.5)]
    return put(task/'TASK-SPEC.json', c)
