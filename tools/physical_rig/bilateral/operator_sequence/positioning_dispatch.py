"""Bootstrap the exact selected B bindings across the task/recovery exec boundary."""
from pathlib import Path
import argparse,json,os,runpy,sys
Q=Path(__file__).resolve().parent
sys.path.insert(0,str(Q/'adapters'))
from workflow_common import read,ref,checked


def select(contract_reference):
    c=read(contract_reference)
    if c['positioning_packages']!=ref(Q/'POSITIONING-PACKAGES-v2.json'):
        raise ValueError('Exact retained positioning selection required')
    entry=read(c['positioning_packages'])['entries'][c['positioning_key']]
    if c['positioning_build']!=entry['build']:raise ValueError('Selected B build differs')
    build=read(entry['build'])
    for item in [*build['binding_files'],*c['source_refs']]:checked(item)
    sys.path[:0]=[entry['bindings'],entry['tooling'],str(Q.parent.parent)]
    return c,entry,build


def dispatch(contract_reference,action,arguments):
    c,entry,build=select(contract_reference)
    if c['hardware_admission'] is not True or c.get('software_fixture') is not False:
        raise ValueError('Software positioning task cannot execute')
    if action not in ('task','lifecycle','terminal-check'):raise ValueError('Explicit positioning operation required')
    from unloaded_runtime_context import environment_reference
    config=read(environment_reference('LIFECYCLE_CONFIG' if action=='lifecycle'else'TASK_CONFIG'))
    if config['execution_contract']!=contract_reference:raise ValueError('Task belongs to another B contract')
    profile=read(config['runtime_profile'])
    if profile['role']!='positioning':raise ValueError('No bilateral/controller role admitted by B dispatcher')
    if config['runtime_build']!=build['runtime']:raise ValueError('B runtime differs')
    key='lifecycle_bundle'if action=='lifecycle'else'owner_bundle'
    if config[key]!=build['lifecycle'if action=='lifecycle'else'owner']:raise ValueError('B owner/lifecycle differs')
    import b_positioning_profile as scope
    if Path(scope.__file__).resolve()!=Path(entry['bindings'])/'b_positioning_profile.py':
        raise ValueError('Positioning scope import collision')
    scope.validate(profile,config['current_binding'])
    if action=='terminal-check':
        from run_unloaded_lifecycle import terminal_proof
        task=Path(config['task_directory']);execution=read(task/'EXECUTION.json')
        terminal_proof(ref(task/'TERMINAL.json'),read(read(execution['recovery_preparation'])['configuration']))
        return dict(passed=True,hardware_calls=0)
    program=Path(entry['tooling'])/('run_unloaded_task.py'if action=='task'else'run_unloaded_lifecycle.py')
    sys.argv=[str(program),*arguments]
    runpy.run_path(str(program),run_name='__main__')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('action',choices=['task','lifecycle','terminal-check'])
    p.add_argument('--contract',required=True);p.add_argument('--sha256',required=True);a,rest=p.parse_known_args()
    dispatch(dict(path=a.contract,sha256=a.sha256),a.action,rest)
