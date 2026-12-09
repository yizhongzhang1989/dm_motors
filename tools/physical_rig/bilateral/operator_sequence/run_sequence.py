"""One owned launch; never restart an attempted sequence."""
from pathlib import Path
import sys,json,time,os
Q=Path(__file__).resolve().parent;sys.path[:0]=[str(Q),str(Q/'adapters')]
from workflow_common import read,ref,put,checked
from remaining_driver import selected
sr=ref(Q/'SEQUENCE.json');s,root=selected(sr);assert root==Q
qa=read(Q/'EXECUTION-ADMISSION-QUALIFICATION.json');assert qa['passed']and qa['sequence']==sr and qa['package']==s['execution_package']
for name in ['ACTUAL-REMAINING-RUN.json','actual-remaining-SPAWN.json','OUTER-OWNER-INTENT.json']:assert not(Q/name).exists(),name
remaining=s['phase_deadline']-time.monotonic();assert remaining>600
put(Q/'OUTER-OWNER-INTENT.json',dict(at=time.monotonic(),pid=os.getpid(),sequence=sr,source=ref(__file__),admission_review=ref(Q/'EXECUTION-ADMISSION-QUALIFICATION.json'),automatic_retry=False,maximum_launches=1,remaining_phase_seconds=remaining))
f=read(s['family_packages'])['families']['positive'];sys.path.insert(0,f['tooling']);from run_unloaded_lifecycle import observe
command=['/usr/bin/python3','-B',checked(s['sequence_launcher']).as_posix(),'--sequence',sr['path'],'--sha256',sr['sha256']]
result=observe(command,read(s['initial_environment']),Q,'actual-remaining',remaining)
receipt=put(Q/'ACTUAL-REMAINING-RUN.json',result)
print(json.dumps(dict(receipt=receipt,returncode=result['returncode'],child_exit_confirmed=result['child_exit_confirmed'])),flush=True)
raise SystemExit(result['returncode'])
