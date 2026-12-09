"""Copy reviewed dependencies and bind an exact C plan or integer-bin translation."""
from pathlib import Path
import csv
import hashlib
import json
import math
import shutil
from ac_independent_recorder_prepare import prepare_recorder


def ref(path):
    p = Path(path).resolve()
    return dict(path=str(p), sha256=hashlib.sha256(p.read_bytes()).hexdigest())


PLAN_SHA = 'db0cae816787622664c587a6cab3dede28bfffff58f2f06879783d2078597105'


def translated_plan(rows, baseline):
    """Only a constant encoder-bin offset; all timing/velocity/P/D/FF unchanged."""
    if not rows or len(rows) != len(baseline):
        raise ValueError('Translated plan length changed')
    step = 25/65535
    delta = (float(rows[0]['position'])-float(baseline[0]['position']))/step
    if not math.isfinite(delta) or abs(delta-round(delta)) > 1e-8 or abs(delta)>524:
        raise ValueError('Translation must be <=524 integer encoder bins')
    delta = round(delta)
    for row, base in zip(rows, baseline):
        if row.keys()!=base.keys() or any(row[k]!=base[k] for k in row if k!='position'):
            raise ValueError('Translated plan changes a non-position field')
        old, new = float(base['position']), float(row['position'])
        if (not math.isfinite(new) or abs(new-old-delta*step)>1e-12
                or int((new+12.5)/step)!=int((old+12.5)/step)+delta):
            raise ValueError('Translated plan position/code mismatch')
    return delta


def prepare(old, plan, dest, reference_plan=None):
    old, plan, dest = map(Path, (old, plan, dest))
    require = lambda ok: None if ok else (_ for _ in ()).throw(ValueError('Preparation binding changed'))
    rows = list(csv.DictReader(plan.open()))
    translation = 0
    if reference_plan is None:
        require(ref(plan)['sha256'] == PLAN_SHA)
    else:
        require(ref(reference_plan)['sha256'] == PLAN_SHA)
        translation = translated_plan(rows, list(csv.DictReader(Path(reference_plan).open())))
    dest.mkdir()
    dependencies = ['trial_contract.py', 'c26_base.py', 'unloaded_c_proof.py', 'unloaded_release_binding.py',
                    'withdrawn_target_reply.py', 'unloaded_native_envelope.py', 'broker_identity.py']
    parents = {}
    for name in dependencies:
        parents[name] = ref(old/name)
        shutil.copyfile(old/name, dest/name)
    first = {k: float(rows[0][k]) for k in ('position', 'velocity', 'kp', 'kd', 'torque')}
    first = dict(mode=1, **first)
    anchor = int((first['position']+12.5)*65535/25)
    require(anchor == 53019+translation)
    p = dest/'c26_base.py'; text = p.read_text()
    old_first = 'FIRST = dict(mode=1, position=7.58716716258488, velocity=0., kp=20.085470085470085, kd=0.20085470085470086, torque=0.)'
    require(text.count(old_first) == 1 and text.count('52656') == 3)
    text = text.replace(old_first, 'FIRST = '+repr(first)).replace('52656', str(anchor))
    p.write_text(text)
    (dest/'c26_contract.py').write_text('from c26_base import *\nimport c26_base as _base\nfrom unloaded_c_proof import derive\nC26Proof = derive(_base)\n')
    root = Path(__file__).parent
    for name in ['ac_independent_proof.py', 'test_ac_independent_proof.py', 'ac_independent_replay.py',
                 'ac_independent_io.py', 'ac_independent_monitor.py', 'ac_independent_parent.py',
                 'ac_independent_exchange.py', 'test_ac_independent_exchange.py',
                 'post_stop_lifecycle.py',
                 'ac_independent_binding.py', 'test_ac_independent_binding.py',
                 'ac_independent_recorder_prepare.py', 'test_ac_independent_recorder.py']:
        shutil.copyfile(root/name, dest/name)
    for name in ['ac_independent_prepare.py', 'ac_independent_private_stop.py', 'ac_independent_private_full.py']:
        shutil.copyfile(root/name, dest/name)
    recorder_parent = old.parent/'ordinary-k20-c26-recorder-preparation-v1/record_only.DRAFT.py'
    parents['recorder'] = ref(recorder_parent)
    prepare_recorder(recorder_parent, dest/'ac_independent_recorder.py')
    shutil.copyfile(plan, dest/'C-plan.csv')
    result = dict(parents=parents, plan=ref(plan), anchor=anchor, translation_bins=translation,
                  reference_plan=ref(reference_plan) if reference_plan else None,
                  scope='Passive proofs only. C plan is exact reference or a validated constant integer-bin position translation; no other C/OffProof edits.',
                  files={p.name: ref(p) for p in sorted(dest.iterdir()) if p.is_file()},
                  hardware_admission=False)
    (dest/'SOURCE.json').write_text(json.dumps(result, indent=2)+'\n')
    return result
