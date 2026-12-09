"""Preparation gate with conservative acquisition windows for the 26 s rig.

No motor I/O. A feasible schedule still requires actual sample coverage. The
historical v1 gate is kept unchanged so its recorded qualifications stay valid.
"""
import ast
import json
from pathlib import Path

import preparation_contract_gate as original
from observation_window_preflight import check as window_check


PROTOCOLS = {
    'fixed_negative_p123_active_current26_v1': ('moving', False, 'fixed_endpoint_moving_after_contact'),
    'fixed_negative_p123_loaded_release26_v1': ('held_contact', False, 'fixed_endpoint_held_contact'),
    'causal_negative_p123_active_current26_v1': ('moving', True, 'causal_moving_after_contact'),
}
HELD_CHANNELS = tuple(f'{axis}_{kind}' for axis in 'ABC'
                      for kind in ('native', 'output'))
FREE_CHANNELS = tuple(f'{axis}_{kind}' for axis in 'AB'
                      for kind in ('native', 'output'))


def profile_values(path):
    keys = {'DURATION', 'PROTOCOL', 'RELEASE_KIND', 'RELEASE_WINDOW',
            'CONTACT_HOLD_WINDOW', 'PLATEAU_WINDOWS'}
    result = {}
    for node in ast.parse(path.read_text(), filename=str(path)).body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id in keys:
                    if target.id in result:
                        raise ValueError('Repeated profile constant')
                    result[target.id] = ast.literal_eval(node.value)
    return result


def check_observation(profile, measurement):
    p = profile_values(original.checked(profile))
    m = json.loads(original.checked(measurement).read_text())
    protocol = p['PROTOCOL']
    if protocol not in PROTOCOLS or m['protocol'] != protocol:
        raise ValueError('Unsupported or mismatched acquisition protocol')
    kind, online, measurement_kind = PROTOCOLS[protocol]
    if p['RELEASE_KIND'] != kind or p['DURATION'] != 26. or \
            m['fixed_input_duration'] != 26. or \
            m['release_event_selected_online'] is not online or \
            m['release_kind'] != measurement_kind or m['metric_window_seconds'] != 5.:
        raise ValueError('Release mode/duration differs from bound profile')
    earliest_end = 26.
    if online:
        if p.get('RELEASE_WINDOW') != (25.55, 25.9) or \
                m['prospective_release_window'] != [25.55, 25.9]:
            raise ValueError('Original causal window after full following required')
        earliest_end = p['RELEASE_WINDOW'][0]
    elif 'RELEASE_WINDOW' in p:
        raise ValueError('Fixed profile cannot declare an online window')
    if m['contact_hold_window'] != list(p['CONTACT_HOLD_WINDOW']) or \
            m['plateau_windows'] != [list(w) for w in p['PLATEAU_WINDOWS']]:
        raise ValueError('Score windows differ from the actual source profile')
    if not m['plateau_windows'] or m['contact_hold_window'] not in m['plateau_windows']:
        raise ValueError('Explicit contact and plateau windows required')
    if m['free_windows'] != ([[21., 25.5]] if kind == 'moving' else []):
        raise ValueError('Complete original free-following window required')
    # C output stops with source withdrawal. All static windows must fit before
    # its earliest possible withdrawal; no caller-supplied longer end is used.
    # A/B capture continues for at least 5 s after C disabled on normal runs.
    acquisition = {channel: [0., earliest_end if channel.startswith('C_')
                             else earliest_end + 5.] for channel in HELD_CHANNELS}
    checks = {}
    for index, window in enumerate(m['plateau_windows']):
        checks[f'held_{index}'] = window_check(window, acquisition)
    for index, window in enumerate(m['free_windows']):
        # Also require the scored trajectory to finish before input removal.
        channels = {c: [0., earliest_end] for c in FREE_CHANNELS}
        checks[f'free_{index}'] = window_check(window, channels)
    if not all(row['passed'] for row in checks.values()):
        raise ValueError('Planned score window lacks acquisition bracket margin')
    return dict(passed=True, profile=profile, measurement=measurement,
                earliest_source_end_s=earliest_end, checks=checks,
                actual_sample_coverage_still_required=True,
                actual_release_5s_coverage_still_required=True,
                performance_credit=0, hardware_admission=False)


def check(manifest):
    observation = manifest['observation']
    if str(original.checked(observation['measurement']).resolve()) != \
            str(Path(manifest['parameter_bundle']['measurement']).resolve()):
        raise ValueError('Observation and execution use different measurement plans')
    observed = check_observation(**observation)
    result = original.check(manifest)
    return dict(result, version=2, observation=observed)
