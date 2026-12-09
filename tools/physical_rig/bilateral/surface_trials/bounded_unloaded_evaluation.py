"""Prospective bindings for unloaded raw audits and controller replay; no I/O."""
import argparse
from pathlib import Path
from build_unloaded_runtime import reference
from unloaded_runtime_context import read, checked, profile_scope, environment_reference, BOUNDED_RETURN_ID
from direct_loaded_evaluation import replay_arguments


def load(role, source):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evaluation',required=True)
    parser.add_argument('--evaluation-sha256',required=True)
    args=parser.parse_args()
    selected=dict(path=args.evaluation,sha256=args.evaluation_sha256)
    c=read(selected);p=read(c['profile']);profile_scope(p)
    if environment_reference('PROFILE')!=c['profile']:
        raise ValueError('Evaluator environment belongs to another profile')
    if (c['schema']!=1 or c['hardware_admission'] is not False
            or p['profile_id']!=BOUNDED_RETURN_ID
            or (role in ('active_raw','replay'))!=(p['role']=='active')):
        raise ValueError('Exact unloaded evaluation role/profile required')
    build=read(c['evaluator_build']);runtime=read(c['runtime_build'])
    if build['evaluators'].get(role)!=reference(source) or runtime['source_bundle']!=p['source_bundle']:
        raise ValueError('Selected evaluator/runtime/source bundle differs')
    for ref in build['files']:checked(ref)
    for row in runtime['changes']:checked(row['after'])
    paths={k:Path(c[k]) for k in ('task_directory','trial_directory','capture_directory','workspace')}
    if not all(p.is_absolute() for p in paths.values()):
        raise ValueError('Absolute selected task paths required')
    task,trial,capture,w=(paths[k] for k in ('task_directory','trial_directory','capture_directory','workspace'))
    admission=read(reference(task/'ROOT-ADMISSION001.json'))
    summary=read(reference(capture/'producer-summary.json'))
    if (selected not in admission['ingress_files'] or not 0<=c['at']<admission['at']<summary['started']
            or p['provenance'].get('software_fixture') or c.get('software_fixture')):
        raise ValueError('Actual prospective admission required; no historical or synthetic qualification')
    parent=read(reference(task/'PARENT-CONFIG.json'))
    if parent['plan']!=p['plan']:
        raise ValueError('Task and evaluated source plan differ')
    return dict(workspace=w,root=w.parent,repository=Path('/home/robot/Documents/dm_motors'),
        tools=Path(__file__).parent,task=task,phase=trial.parent,trial_directory=trial,
        capture_directory=capture,trial=c['trial'],
        supervisor=Path(c['runtime_build']['path']).parent/p['role']/'supervisor',
        replay_directory=trial/'replay',replay_arguments=replay_arguments(read(p['parameter_reference'])),
        source_bundle=p['source_bundle'],evaluation=selected,
        restoration=trial/'restoration/completed/COMPLETED.json',fresh=trial/'FINAL-HARDWARE.json')
