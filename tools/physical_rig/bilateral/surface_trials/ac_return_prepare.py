"""Freeze phase98 capture runtime with one newly reviewed reverse input.

Preparation is private-test only. Full selected model, process tests, native
entry and fresh actual review are still required to admit hardware separately.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil

from ac_return_loading_envelope import validate_plan


def ref(path):
    path=Path(path).resolve()
    return dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def prepare(old, plan, baseline, dest):
    old,plan,baseline,dest=map(Path,(old,plan,baseline,dest))
    parent=json.loads((old/'SOURCE.json').read_text())
    assert all(ref(v['path'])==v for v in parent['files'].values())
    assert ref(baseline)['sha256']=='db0cae816787622664c587a6cab3dede28bfffff58f2f06879783d2078597105'
    rows=list(csv.DictReader(plan.open()));original=list(csv.DictReader(baseline.open()))
    selected=validate_plan(rows,original)
    assert not dest.exists();shutil.copytree(old,dest)
    shutil.copyfile(plan,dest/'C-plan.csv')
    for name in ('ac_return_loading_envelope.py','test_ac_return_loading_envelope.py','ac_return_prepare.py'):
        shutil.copyfile(Path(__file__).with_name(name),dest/name)
    file=dest/'c26_base.py';text=file.read_text()
    old_first="FIRST = {'mode': 1, 'position': 7.924773022049288, 'velocity': 0.0, 'kp': 20.085470085470085, 'kd': 0.20085470085470086, 'torque': 0.0}"
    first=dict(mode=1,**{k:float(rows[0][k]) for k in ('position','velocity','kp','kd','torque')})
    replacements={old_first:'FIRST = '+repr(first),
        'FIRST_CODES = (53541, 2047, 164, 164, 2047)':'FIRST_CODES = (53911, 2047, 328, 128, 2047)',
        'from unloaded_native_envelope import wire_allowed, target_allowed':'from ac_return_loading_envelope import wire_allowed, target_allowed'}
    for before,after in replacements.items():
        assert text.count(before)==1;text=text.replace(before,after)
    assert text.count('53541')==2
    text=text.replace('53541','53911');file.write_text(text)
    # The fake kinematics get the same A entry as the selected finite model.
    file=dest/'ac_independent_private_full.py';text=file.read_text()
    before="c['origins']={'1':6.458153247833252,'2':-334.4351312380084,'3':FIRST['position']}"
    assert text.count(before)==1
    text=text.replace(before,"c['origins']={'1':6.11704683303833,'2':-334.4351312380084,'3':FIRST['position']}")
    file.write_text(text)
    (dest/'SOURCE.json').unlink()  # only the newly copied manifest, not the parent
    result=dict(parent=ref(old/'SOURCE.json'),plan=ref(plan),baseline=ref(baseline),selected=selected,
        preparation_source=ref(__file__),hardware_admission=False,
        scope='One fixed reverse input. Old translated_plan <=524 rule and shared envelope unchanged; all stop/freshness/source/native-limit logic inherited.',
        files={p.name:ref(p) for p in dest.iterdir() if p.is_file()})
    (dest/'SOURCE.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('old','plan','baseline','dest'):p.add_argument('--'+name,required=True)
    a=p.parse_args();print(json.dumps(prepare(a.old,a.plan,a.baseline,a.dest)['selected']))
