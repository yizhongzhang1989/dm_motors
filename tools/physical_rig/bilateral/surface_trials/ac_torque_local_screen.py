"""Local delayed native-loop screen, with exact matrix parity to phase90."""
import argparse
import ast
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.linalg import eig


def main(output):
    N=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop')
    W=N/'resume-20261118-contact';sys.path.insert(0,str(N))
    import root_session96_C_event_enabled_support as current
    m=current.m;D=Path(output);D.mkdir()
    parent=W/'session90_ac_local.py'
    assert m.sha(parent)=='81f68747f358a90f105e317556b5511c1fba5bba8cd44c7226fd1bc2903bd493'
    model=W/'session100-ac-torque-release-model003/J1-zero--0/models.json'
    v=m.read(model)
    a,c=[dict(v['defaults']['parameters'],**v['motors'][f'motor_{i}']['parameters'])for i in (1,3)]
    namespace=dict(math=math,np=np,a=a,c=c,link=v['couplings']['ac'],Da=1.)
    tree=ast.parse(parent.read_text())
    node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='matrix')
    # Extract only the old pure equation; do not import its stale runtime wrapper.
    exec(compile(ast.Module(body=[node],type_ignores=[]),str(parent),'exec'),namespace)
    old=m.read(W/'session90-ac-local001/RESULT.json')
    selections=[('ramp_D'+str(code),0.,code*5/4095,True)for code in (64,128,164,205,256,328,819)]
    selections += [('rest',328*500/4095,128*5/4095,True),('Coff',0.,0.,False)]
    m.write(D/'INTENT.json',dict(source=m.ref(__file__),equation=m.ref(parent),model=m.ref(model),
        selections=selections,scope='Unsaturated, unquantized homogeneous zero-friction local map only; no input or finite-trajectory qualification.',
        before=current.fresh(),hardware_admission=False))
    parity=[];rows=[]
    for factor in (1,4):
        for hz in (32000,64000):
            for branch in ('free','engaged'):
                namespace.update(Pc=164*500/4095,Dc=164*5/4095)
                matrix=namespace['matrix'](factor,hz,True,True,branch=='engaged')
                oldrow=next(r for r in old['rows']if r['factor']==factor and r['hz']==hz and
                            r['stage']=='A_local_C_drive' and r['branch']==branch)
                assert m.ref(oldrow['matrix']['path'])==oldrow['matrix']
                with np.load(oldrow['matrix']['path'])as archive:
                    assert np.array_equal(matrix,archive['M'])
                parity.append(dict(factor=factor,hz=hz,branch=branch,exact_matrix=True,parent=oldrow['matrix']))
                for stage,kp,kd,enabled in selections:
                    namespace.update(Pc=kp,Dc=kd)
                    matrix=namespace['matrix'](factor,hz,True,enabled,branch=='engaged')
                    values,vectors=eig(matrix,left=False,right=True)
                    norm=np.linalg.norm(matrix,np.inf)
                    residual=max(float(np.linalg.norm(matrix@vectors[:,i]-z*vectors[:,i],np.inf)/
                        ((norm+abs(z))*np.linalg.norm(vectors[:,i],np.inf)))for i,z in enumerate(values))
                    assert residual<1e-8
                    unit=np.abs(values-1)<1e-8;nonunit=np.flatnonzero(~unit)
                    ix=int(nonunit[np.argmax(abs(values[nonunit]))]);z=values[ix]
                    growth=float(math.log(abs(z))*hz);frequency=abs(float(np.angle(z)/(2*np.pi)*hz))
                    artifact=D/f'J{factor}-{hz}-{stage}-{branch}.npz'
                    with artifact.open('xb')as f:np.savez_compressed(f,M=matrix,eigenvalues=values,right=vectors)
                    row=dict(factor=factor,hz=hz,stage=stage,branch=branch,growth=growth,frequency=frequency,
                        unit_count=int(np.sum(unit)),expanding_count=int(np.sum(abs(values)>1+1e-8)),
                        residual=residual,matrix=m.ref(artifact))
                    rows.append(row)
                    print(json.dumps({k:v for k,v in row.items()if k not in ('matrix','residual')}),flush=True)
    m.write(D/'RESULT.json',dict(completed=True,intent=m.ref(D/'INTENT.json'),parity=parity,rows=rows,
        after=current.fresh(),hardware_admission=False,
        scope='Local expansion can reject a candidate; nonexpansion cannot bound gap transitions, quantization, finite peaks or release drift.'))


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--output',required=True)
    main(ap.parse_args().output)
