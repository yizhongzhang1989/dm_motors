"""Freeze phase99 recording/stop runtime around one exact torque-ramp input."""
import argparse
import csv
import json
from pathlib import Path
import shutil

from ac_independent_actual_audit import ref
from ac_takeup_bounded_loading_envelope import validate_plan


def prepare(old,plan,baseline,dest):
    old,plan,baseline,dest=map(Path,(old,plan,baseline,dest))
    parent=json.loads((old/'SOURCE.json').read_text())
    assert all(ref(v['path'])==v for v in parent['files'].values())
    assert ref(baseline)['sha256']=='db0cae816787622664c587a6cab3dede28bfffff58f2f06879783d2078597105'
    with plan.open()as f:rows=list(csv.DictReader(f))
    with baseline.open()as f:original=list(csv.DictReader(f))
    selected=validate_plan(rows,original)
    assert not dest.exists();shutil.copytree(old,dest)
    shutil.copyfile(plan,dest/'C-plan.csv')
    for name in ('ac_takeup_bounded_loading_envelope.py','test_ac_takeup_bounded_loading_envelope.py','ac_takeup_bounded_prepare.py'):
        shutil.copyfile(Path(__file__).with_name(name),dest/name)
    # This inherited test explicitly requires the consumed reverse C-plan.
    # Remove it only from this new copy; its frozen parent remains unchanged.
    (dest/'test_ac_return_loading_envelope.py').unlink()
    file=dest/'c26_base.py';text=file.read_text()
    old_first="FIRST = {'mode': 1, 'position': 8.065918974593728, 'velocity': 0.0, 'kp': 40.10989010989011, 'kd': 0.1568986568986569, 'torque': -0.0}"
    first=dict(mode=1,**{k:float(rows[0][k])for k in ('position','velocity','kp','kd','torque')})
    replacements={old_first:'FIRST = '+repr(first),
        'FIRST_CODES = (53911, 2047, 328, 128, 2047)':'FIRST_CODES = (53519, 2047, 328, 128, 2047)',
        'from ac_return_loading_envelope import wire_allowed, target_allowed':'from ac_takeup_bounded_loading_envelope import wire_allowed, target_allowed'}
    for before,after in replacements.items():
        assert text.count(before)==1;text=text.replace(before,after)
    assert text.count('53911')==2
    text=text.replace('53911','53519');file.write_text(text)
    file=dest/'ac_independent_private_full.py';text=file.read_text()
    before="c['origins']={'1':6.11704683303833,'2':-334.4351312380084,'3':FIRST['position']}"
    assert text.count(before)==1
    text=text.replace(before,"c['origins']={'1':6.2535786628723145,'2':-334.4351312380084,'3':FIRST['position']}")
    file.write_text(text)
    (dest/'SOURCE.json').unlink()
    result=dict(parent=ref(old/'SOURCE.json'),plan=ref(plan),baseline=ref(baseline),selected=selected,
        preparation_source=ref(__file__),hardware_admission=False,
        scope='Fixed hold,49-code take-up shelf and100-code final ramp only. All source/native-effort/freshness/stop guards inherited. Fake driver follows the position field and cannot prove ramp motion. Original low-speed failures remain.',
        files={p.name:ref(p)for p in dest.iterdir()if p.is_file()})
    (dest/'SOURCE.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('old','plan','baseline','dest'):p.add_argument('--'+name,required=True)
    a=p.parse_args();print(json.dumps(prepare(a.old,a.plan,a.baseline,a.dest)['selected']))
