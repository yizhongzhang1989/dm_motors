"""Full outbound/return following evidence for the frozen unloaded input.

Uses the existing v10 kernel and actual controller origins. No hardware I/O,
window fitting, new error limits, or complete contact-cycle credit.
"""
import csv
from pathlib import Path
import numpy as np
import unloaded_burden_capture as capture
import free_burden_start_reverse26 as profile
from saved_following_v10 import assess as following
from unloaded_burden_evidence import window

# Include each complete movement and its first0.5s of settling.
WINDOWS = (('outbound', 0., 8.5, -1), ('return', 14., 17.9, 1),
           ('setup_return', 19., 21., 1))
LIMITS = dict(maximum_absolute_error=.010384615384615384,
              time_weighted_RMS_error=.005192307692307692,
              final_absolute_error=.005192307692307692,
              maximum_backward_departure_B=.002076923076923077)


def assess(spec):
    if spec['kind'] != 'active':
        raise ValueError('Active capture required for controller following')
    audit = capture.read(spec['physical_audit'])
    if not all(audit.get(k) is True for k in ('protocol_passed', 'original_execution_complete', 'normal_interval_qualified')):
        raise ValueError('Actual raw capture did not qualify')
    for key in ('parent_result', 'source_summary', 'feedback', 'commands', 'source_plan'):
        if not capture.contains_ref(audit, spec[key]):
            raise ValueError('Following input not bound by raw audit: '+key)
    source = capture.read(spec['source_summary'])
    parent = capture.read(spec['parent_result'])
    replay = capture.read(spec['controller_replay'])
    lifecycle = capture.read(replay['actual_inputs'])
    if replay.get('passed') is not True or not capture.contains_ref(lifecycle, spec['physical_audit']):
        raise ValueError('Actual controller replay and lifecycle required')
    go = source['started']
    full_input = (source.get('success') is True and source['planned_duration'] == 26.
                  and 26. <= source['actual_duration'] <= 26.004 and source['release_trigger'] == go+26.)
    with capture.checked(spec['source_plan']).open() as stream:
        plan = list(csv.DictReader(stream))
    anchor = int((float(plan[0]['position'])+12.5)*65535/25)
    current_plan = len(plan) == 13001 and all(
        float(row['time']) == i/500. and int(row['axis']) == 3 and all(
            float(row[k]) == profile.target_at(i, anchor, .3)[k]
            for k in ('position', 'velocity', 'kp', 'kd', 'torque'))
        for i, row in enumerate(plan))
    root = Path(spec['feedback']['path']).parent
    recording_ref = capture.reference(root/'recorder-result.json')
    if not capture.contains_ref(audit, recording_ref):
        raise ValueError('Following controller-state recording not bound by raw audit')
    recording = capture.read(recording_ref)
    state_path = root/'bilateral.jsonl'
    state_ref = capture.reference(state_path)
    saved = recording['files']['bilateral.jsonl']
    if saved['sha256'] != state_ref['sha256'] or saved['size'] != state_path.stat().st_size:
        raise ValueError('Actual controller-state recording changed')
    states = capture.records(state_ref)
    feedback = [row for row in capture.records(spec['feedback']) if go-.05 <= row['receive_time'] <= go+26.05]
    b = np.array([(row['receive_time']-go, row['position']) for row in feedback if row['axis'] == 2])
    whole = window(b, 0., 26., 2)
    lower, upper = float(whole[:, 1].min()-profile.LOWER), float(profile.UPPER-whole[:, 1].max())
    free = min(lower, upper) >= profile.RESERVE
    scores = []
    for name, lo, hi, direction in WINDOWS:
        stroke = profile.SETUP_RETURN_STROKE if name == 'setup_return' else .1575
        speed = (abs(profile.SETUP_RETURN_RATE) if name == 'setup_return'
                 else profile.STARTUP_RATE if name == 'outbound' else .05)
        scored = following(feedback, states, lifecycle_origins=lifecycle['origins'],
                           protocol_verified=True, lifecycle_verified=True,
                           expected_source=parent['controller_source'], go=go, begin=lo, end=hi,
                           direction=direction, free_verified=free, requested_stroke_rad=stroke,
                           requested_speed=speed)
        native = scored['score']
        caps = {k: bool(native['metrics'].get(k, float('inf')) <= v+1e-12) for k, v in LIMITS.items()}
        scores.append(dict(name=name, window=[lo, hi], native=native, absolute_caps=caps,
                           requested_stroke_rad=stroke, requested_speed_rad_s=speed,
                           passed=native['status'] == 'passed' and all(caps.values())))
    return dict(passed=bool(full_input and current_plan and free and all(s['passed'] for s in scores)),
                raw_audit=spec['physical_audit'], actual_replay=spec['controller_replay'],
                actual_lifecycle=replay['actual_inputs'], recording=recording_ref, controller_states=state_ref,
                source_plan=spec['source_plan'], full26_input=bool(full_input), current_profile=bool(current_plan),
                full_free_clearance=dict(lower=lower, upper=upper, required=profile.RESERVE, passed=bool(free)),
                windows=scores, absolute_limits=LIMITS, requested_stroke_rad=.1575,
                original_controller_origins=lifecycle['origins'], historical_credit=0,
                hardware_admission=False, complete_cycle_qualified=False, lightness_qualified=False)
