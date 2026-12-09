"""Read immutable direct-loaded scoring inputs; no process or hardware control."""
import argparse
import json
from pathlib import Path
import sys

from build_unloaded_runtime import reference as ref
from unloaded_runtime_context import checked, read as read_ref, profile_scope, HELD_PROFILE_ID


def read(path):
    return json.loads(Path(path).read_text())


def put(path,value):
    with Path(path).open('x')as stream:
        json.dump(value,stream,indent=2,allow_nan=False);stream.write('\n')


def replay_arguments(parameters):
    """Use both identical copies of the actual selected gains, never a K20 default."""
    coupling, local, stiffness = (parameters[k] for k in ('coupling_damping','local_damping','stiffness'))
    return [str(v) for v in (coupling,local,local,stiffness,stiffness)]


def validate_native_alignment_policy(selected):
    """An explicit new policy is required; old contracts never opt in silently."""
    from native_release_alignment import VERSION
    from native_bracket_release_alignment import VERSION as BRACKET_VERSION
    policy=read_ref(selected)
    if (policy['version'] not in (VERSION, BRACKET_VERSION) or policy['hardware_admission']is not False
            or policy['historical_qualification_credit']is not False
            or policy['observation_s']!=5. or policy['maximum_gap_s']!=.020
            or policy['maximum_pair_skew_s']!=.005
            or policy['numeric_thresholds_changed']is not False
            or policy['output81_alignment_changed']is not False):
        raise ValueError('Exact prospective native alignment policy required')
    module = ('native_bracket_release_alignment.py' if policy['version']==BRACKET_VERSION
              else 'native_release_alignment.py')
    if policy['version']==BRACKET_VERSION:
        if (policy.get('future_endpoints_for_qualification') is not True
                or policy.get('equal_integer_codes_required') is not True
                or policy.get('maximum_witness_spacing_s') != .005
                or policy.get('online_feedback_exemption') is not False):
            raise ValueError('Exact offline equal-code bracket witness policy required')
    names={module,'held_input_release.py',
           'usability_release.py','usability_release_v5.py','usability_release_v6.py',
           'release_recovery.py','output_release_observability.py',
           'usability_acceptance.json','usability_acceptance_v3.json',
           'usability_acceptance_v5.json','usability_acceptance_v6.json'}
    dependencies=policy['dependencies']
    directory=Path('/home/robot/Documents/dm_motors/tools/physical_rig/bilateral/surface_trials')
    if {Path(r['path']).name for r in dependencies}!=names or len(dependencies)!=len(names):
        raise ValueError('Complete observation and numerical dependency closure required')
    for item in dependencies:
        if Path(item['path']).parent!=directory:
            raise ValueError('Unexpected observation dependency location')
        checked(item)
    return policy


def load(role,source):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evaluation',required=True)
    parser.add_argument('--evaluation-sha256',required=True)
    args=parser.parse_args()
    selected=dict(path=args.evaluation,sha256=args.evaluation_sha256)
    c=read_ref(selected);p=read_ref(c['profile']);profile_scope(p)
    if (c['schema']!=1 or c['hardware_admission']is not False
            or type(c['software_fixture'])is not bool or not c['trial'].startswith('AB')
            or p['profile_id']!=HELD_PROFILE_ID or p['role']!='active'):
        raise ValueError('Exact direct-loaded evaluation scope required')
    build=read_ref(c['evaluator_build']);runtime=read_ref(c['runtime_build'])
    if build['evaluators'].get(role)!=ref(source):
        raise ValueError('Scorer does not belong to selected immutable evaluator bundle')
    for item in build['files']:checked(item)
    for key in ('measurement','scoring_contract','registered_epoch','approach_contract'):
        checked(c[key])
    task,trial,capture=(Path(c[k])for k in('task_directory','trial_directory','capture_directory'))
    if not all(q.is_absolute()for q in(task,trial,capture,Path(c['workspace']))):
        raise ValueError('Absolute task/capture locations required')
    profile=read_ref(c['profile']);measurement=read_ref(c['measurement'])
    if (measurement['profile_id']!=profile['profile_id']or measurement['plan']!=profile['plan']
            or measurement['parameters']!=read_ref(profile['parameter_reference'])
            or measurement['registered_native_epoch_path']!=c['registered_epoch']['path']
            or ref(trial/'MEASUREMENT-PLAN001.json')!=c['measurement']):
        raise ValueError('Measurement, parameters, plan or registered epoch differs')
    admission=read(task/'ROOT-ADMISSION001.json')
    for item in (selected,c['measurement'],read_ref(c['scoring_contract'])['loaded_release_contract'],c['registered_epoch']):
        if item not in admission['ingress_files']:raise ValueError('Scoring inputs not pinned before GO')
    if not 0<=c['at']<admission['at']:
        raise ValueError('Scoring specification must precede final admission')
    alignment=build.get('native_alignment')
    if alignment is not None:
        policy=validate_native_alignment_policy(alignment)
        loaded=read_ref(read_ref(c['scoring_contract'])['loaded_release_contract'])
        if (measurement.get('native_release_alignment')!=alignment
                or loaded.get('native_release_alignment')!=alignment
                or alignment not in admission['ingress_files']
                or not 0<=policy['at']<admission['at']):
            raise ValueError('Native alignment must be explicitly pinned before GO')
        parameters=measurement['parameters']
        if (measurement['stiffness']!=parameters['stiffness']
                or measurement['spring_HF_stiffness']!=parameters['stiffness']*parameters['spring_high_frequency_ratio']
                or loaded['parameters']!=profile['parameter_reference']
                or loaded['stiffness']!=parameters['stiffness']
                or loaded['local_damping']!=parameters['local_damping']
                or loaded['coupling_damping']!=parameters['coupling_damping']):
            raise ValueError('Measurement metadata differs from actual selected gains')
    elif measurement.get('native_release_alignment')is not None:
        raise ValueError('Legacy evaluator cannot implement a new observation policy')
    epoch=read_ref(c['registered_epoch'])
    if epoch['reference']!=measurement['registered_native_reference']:
        raise ValueError('Registered epoch belongs to another independent reference')
    if not c['software_fixture']:
        if profile.get('provenance',{}).get('software_fixture')or epoch.get('synthetic_fixture_only')or epoch.get('software_fixture'):
            raise ValueError('Synthetic observations cannot score a physical task')
        base=read(task/'TASK-CONFIG.json')
        if base['runtime_profile']!=c['profile']or base['runtime_build']!=c['runtime_build']or base['trial_id']!=c['trial']:
            raise ValueError('Actual executed task and scoring scope differ')
    workspace=Path(c['workspace']);tools=Path('/home/robot/Documents/dm_motors/tools/physical_rig/bilateral/surface_trials')
    return dict(workspace=workspace,root=workspace.parent,repository=tools.parents[3],tools=tools,
        task=task,phase=trial.parent,trial_directory=trial,capture_directory=capture,trial=c['trial'],
        supervisor=Path(c['runtime_build']['path']).parent/'active/supervisor',
        helpers=Path(c['evaluator_build']['path']).parent/'helpers',
        helper_closure=Path(build['helper_closure']['path']),
        scoring_contract=Path(c['scoring_contract']['path']),approach_contract=Path(c['approach_contract']['path']),
        physical_intent=task/'PHYSICAL-INTENT.json',replay_directory=trial/'replay',
        parameters=measurement['parameters'],
        native_alignment=alignment,
        replay_arguments=replay_arguments(measurement['parameters']))
