"""Freeze the tested recording barrier around the native181 repeat input."""
import argparse
import csv
import json
from pathlib import Path
import shutil
from ac_independent_actual_audit import ref
from ac_torque_repeat_envelope import validate_plan


def prepare(old, plan, baseline, dest):
    old, plan, baseline, dest = map(Path, (old, plan, baseline, dest))
    parent = json.loads((old/'SOURCE.json').read_text())
    assert all(ref(v['path']) == v for v in parent['files'].values())
    assert ref(baseline)['sha256'] == 'db0cae816787622664c587a6cab3dede28bfffff58f2f06879783d2078597105'
    with plan.open() as f: rows = list(csv.DictReader(f))
    with baseline.open() as f: original = list(csv.DictReader(f))
    selected = validate_plan(rows, original)
    assert not dest.exists();shutil.copytree(old, dest)
    shutil.copyfile(plan, dest/'C-plan.csv')
    for name in ('ac_torque_repeat_envelope.py', 'test_ac_torque_repeat_envelope.py', 'ac_torque_repeat_prepare.py'):
        shutil.copyfile(Path(__file__).with_name(name), dest/name)
    # This inherited test deliberately binds AC009's consumed plan.
    (dest/'test_ac_takeup_bounded_loading_envelope.py').unlink()
    p = dest/'c26_base.py';text = p.read_text()
    assert text.count('53519') == 3
    assert text.count('7.916380560006104') == 1
    text = text.replace('53519', '53586').replace('7.916380560006104', repr(float(rows[0]['position'])))
    text = text.replace('ac_takeup_bounded_loading_envelope', 'ac_torque_repeat_envelope')
    p.write_text(text)
    p = dest/'ac_independent_private_full.py';text = p.read_text()
    assert text.count('6.2535786628723145') == 1
    p.write_text(text.replace('6.2535786628723145', '6.2406206130981445'))
    (dest/'SOURCE.json').unlink()
    result = dict(parent=ref(old/'SOURCE.json'), plan=ref(plan), baseline=ref(baseline), selected=selected,
                  preparation_source=ref(__file__), hardware_admission=False,
                  scope='Same finite staged torque waveform, reanchored to native181. Recording barrier and all motion/stop guards unchanged. No physical admission.',
                  files={p.name:ref(p) for p in dest.iterdir() if p.is_file()})
    (dest/'SOURCE.json').write_text(json.dumps(result, indent=2)+'\n')
    return result


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    for name in ('old', 'plan', 'baseline', 'dest'):p.add_argument('--'+name, required=True)
    a = p.parse_args();print(json.dumps(prepare(a.old, a.plan, a.baseline, a.dest)['selected']))
