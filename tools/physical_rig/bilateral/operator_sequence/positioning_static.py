"""One declared static A/C acquisition on the current disabled ordinary core."""
from pathlib import Path
import argparse,json,os,subprocess,sys,time
Q=Path(__file__).resolve().parent;W=Q.parent
sys.path.insert(0,str(Q/'adapters'))
from workflow_common import ref,read,put,checked,module,STATUS


def run(contract_reference):
    c=read(contract_reference);d=Path(c['static_directory']);selection=read(c['static_package'])
    expected=Q/('POSITIVE-POSITIONING-STATIC-PACKAGE.json' if c['positioning_key'].startswith('positive_') else 'POSITIONING-STATIC-PACKAGE.json')
    if c['static_package']!=ref(expected):
        raise ValueError('Exact static reader selection required')
    if c.get('hardware_admission') is not True or c.get('software_fixture') is not False:
        raise ValueError('Software static task cannot execute')
    sequence=read(c['sequence_plan']);state=read(STATUS);root=Path(c['sequence_plan']['path']).parent
    if (state['active_phase']!=str(root) or not state['work_in_progress'] or not state['all_axes_disabled']
            or not state['normal_restoration_complete'] or state['current_binding']!=c['current_binding']
            or state['current_wrapper']!=c['current_wrapper'] or dict(os.environ)!=read(c['current_environment'])
            or sequence['hardware_admission'] is not True or (root/'SEQUENCE-FAILURE.json').exists()
            or Path(c['closed_marker']).exists() or time.monotonic()+600>=c['phase_deadline']
            or time.monotonic()>=c['preparation_deadline']):raise ValueError('Current static scope changed or expired')
    from sequence_budget import validate
    validate(c['resource_reservation'],c['sequence_plan'],'B',c['reserved_B_trial'])
    for item in selection['files']:checked(item)
    sys.path[:0]=[selection['tooling'],str(W.parent)]
    from prepare_unloaded_task import prepare_entry
    from run_unloaded_lifecycle import observe
    from static_held_entry import derive
    observer=module('B_static_actual_core',checked(c['current_wrapper']))
    if observer.D!=read(c['current_binding']):raise ValueError('Current observer mismatch')
    if (d/'STATIC-BEFORE.json').exists():raise ValueError('One static acquisition only')
    d.mkdir(exist_ok=True)
    fresh=put(d/'STATIC-BEFORE.json',observer.fresh())
    profile=module('B_static_profile',checked(selection['profile_preparer'])).prepare(
        output=d/'STATIC-READ-PROFILE.json',fresh=fresh,execution_contract=contract_reference)
    entry=prepare_entry(output=d/'static-reader',profile_ref=profile,current_wrapper=c['current_wrapper'],
        current_binding=c['current_binding'],execution_contract=contract_reference,owner_bundle=selection['owner'],
        runtime_build=selection['runtime'],base_environment=c['current_environment'],workspace=W,hardware_admission=True)
    prepared=read(entry)
    result=subprocess.run(['/usr/bin/python3','-B',selection['prefix']['path']],env=read(prepared['environment']),
        capture_output=True,text=True,timeout=25)
    put(d/'STATIC-PREFIX-RUN.json',dict(returncode=result.returncode,stdout=result.stdout,stderr=result.stderr))
    if result.returncode or json.loads(result.stdout).get('passed')is not True:raise RuntimeError('Static prefix rejected')
    result=observe(prepared['command'],read(prepared['environment']),d/'static-reader','actual-reader',prepared['maximum_elapsed_seconds'])
    put(d/'static-reader/OWNER-RUN.json',result)
    if result['returncode']:raise RuntimeError('Static acquisition failed; no retry')
    return put(d/'STATIC-ENTRY.json',derive(ref(d/'static-reader/capture/ENTRY.json'),contract_reference))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--contract',required=True);p.add_argument('--sha256',required=True);a=p.parse_args()
    print(json.dumps(run(dict(path=a.contract,sha256=a.sha256))))
