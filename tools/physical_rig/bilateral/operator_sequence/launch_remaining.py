"""Exact outer public-entry bootstrap; keeps the prepared helper environment intact."""
from pathlib import Path
import argparse,hashlib,json,os,runpy,sys
Q=Path(__file__).resolve().parent;P=Q
def reference(p):
    p=Path(p).resolve();return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def checked(r):
    if reference(r['path'])!=r:raise ValueError('Changed bootstrap input: '+r['path'])
    return Path(r['path'])
def read(r):return json.loads(checked(r).read_text())


def launch(plan_reference):
    p=read(plan_reference)
    if p.get('hardware_admission')is not True or p.get('software_fixture')is not False:
        raise ValueError('Software sequence cannot execute')
    if p['sequence_launcher']!=reference(__file__) or p['sequence_driver']!=reference(P/'remaining_driver.py'):
        raise ValueError('Exact prospective outer launcher and public driver required')
    wrapper=checked(p['initial_wrapper'])
    if wrapper.parent!=P.parent.parent:raise ValueError('Unexpected current observer parent')
    checked(p['initial_binding']);read(p['execution_package'])
    if dict(os.environ)!=read(p['initial_environment']):raise ValueError('Exact current ordinary helper environment required')
    # runpy keeps this actual interpreter path. A second exec would discard it.
    sys.path.insert(0,str(wrapper.parent))
    program=checked(p['sequence_driver'])
    sys.argv=[str(program),'--sequence',plan_reference['path'],'--sha256',plan_reference['sha256']]
    runpy.run_path(str(program),run_name='__main__')


if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__);a.add_argument('--sequence',required=True);a.add_argument('--sha256',required=True);args=a.parse_args()
    launch(dict(path=args.sequence,sha256=args.sha256))
