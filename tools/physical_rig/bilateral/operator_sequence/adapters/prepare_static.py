"""One original paired32 static reader, then exact frozen-pose derivation."""
from pathlib import Path
import argparse,json,subprocess,sys,time
from workflow_common import admission,ref,read,put,module,checked,STATUS,WORKSPACE


def prepare(contract_reference):
    c,family,directory=admission(contract_reference)
    state=read(STATUS)
    if (state['current_binding'] != c['initial_binding'] or state['current_wrapper'] != c['initial_wrapper']
            or not state['normal_restoration_complete'] or not state['all_axes_disabled']):
        raise ValueError('Case initial ordinary core changed')
    sys.path.insert(0,str(WORKSPACE.parent))
    observer=module('static_current_core',checked(c['initial_wrapper']))
    fr=put(directory/'STATIC-BEFORE.json',observer.fresh())
    profile=module('selected_static_profile',checked(c['static_profile_preparer'])).prepare(
        output=directory/'STATIC-READ-PROFILE.json',fresh=fr,execution_contract=contract_reference)
    from prepare_unloaded_task import prepare_entry
    from run_unloaded_lifecycle import observe
    from static_held_entry import derive
    entry=prepare_entry(output=directory/'static-reader',profile_ref=profile,
        current_wrapper=c['initial_wrapper'],current_binding=c['initial_binding'],execution_contract=contract_reference,
        owner_bundle=c['static_owner_bundle'],runtime_build=c['static_runtime_build'],
        base_environment=c['initial_environment'],workspace=WORKSPACE,hardware_admission=True)
    prepared=read(entry)
    command=['/usr/bin/python3','-B',c['static_prefix_worker']['path'],'current']
    result=subprocess.run(command,env=read(prepared['environment']),capture_output=True,text=True,timeout=20)
    put(directory/'STATIC-SELECTED-PREFIX-RUN.json',dict(command=command,returncode=result.returncode,stdout=result.stdout,stderr=result.stderr))
    if result.returncode or json.loads(result.stdout).get('passed') is not True:
        raise RuntimeError('Actual selected static prefix rejected')
    result=observe(prepared['command'],read(prepared['environment']),directory/'static-reader','actual-reader',prepared['maximum_elapsed_seconds'])
    put(directory/'static-reader/OWNER-RUN.json',result)
    if result['returncode']:raise RuntimeError('Actual static reader failed; no retry')
    entry_reference=put(directory/'STATIC-ENTRY.json',derive(ref(directory/'static-reader/capture/ENTRY.json'),contract_reference))
    return put(directory/'ACTIVE-ENTRY-CORE.json',dict(passed=True,at=time.monotonic(),current_wrapper=c['initial_wrapper'],
        current_binding=c['initial_binding'],static_entry=entry_reference,normal_restoration_complete=True,
        new_positioning_calls=0,hardware_admission=False))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--contract',required=True);p.add_argument('--sha256',required=True);a=p.parse_args()
    print(json.dumps(prepare(dict(path=a.contract,sha256=a.sha256))))
