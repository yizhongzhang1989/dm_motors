"""Prepare isolated model/auditor copies for the stronger motion witness."""
from pathlib import Path
import shutil
import hashlib


def model(source):
    rig=Path(source)/'probe/three_motor_rig'
    file=rig/'fixture.cpp';text=file.read_text()
    assert text.count('#include "contact_motion_detector.hpp"')==1
    assert text.count('contact_motion::')==2
    text=text.replace('#include "contact_motion_detector.hpp"','#include "contact_motion_margin.hpp"')
    text=text.replace('contact_motion::','contact_motion_margin::')
    file.chmod(0o644);file.write_text(text)
    shutil.copy2(Path(__file__).with_name('contact_motion_margin.hpp'),rig/'contact_motion_margin.hpp')


def auditor(destination):
    root=Path(__file__).parent
    text=(root/'contact_model_audit.py').read_text()
    before='from contact_release_trigger import MovingUnloadTrigger, Observation, POSITION_BIN'
    assert text.count(before)==1
    text=text.replace(before,'from contact_release_trigger import Observation, POSITION_BIN\n'
        'from contact_release_margin import MarginUnloadTrigger as MovingUnloadTrigger')
    text=text.replace('import argparse','import argparse\nimport sys\nsys.path.insert(1,'+repr(str(root))+')',1)
    text=text.replace("audit=ref(__file__),metric=ref(METRIC),hardware_admission=False,",
        "audit=ref(__file__),metric=ref(METRIC),hardware_admission=False,\n"
        "        motion_margin_implementation=ref(Path("+repr(str(root))+ ")/'contact_release_margin.py'),")
    with Path(destination).open('x') as f:f.write(text)


def supervisor(parent,destination):
    parent,destination=Path(parent),Path(destination)
    for line in (parent/'SOURCE-SHA256.txt').read_text().splitlines():
        digest,name=line.split('  ',1)
        assert hashlib.sha256((parent/name).read_bytes()).hexdigest()==digest
    shutil.copytree(parent,destination)
    witness=destination/'contact_release_witness.py'
    witness.rename(destination/'contact_release_witness_base.py')
    with witness.open('x') as f:
        f.write('from contact_release_witness_base import *\n'
            'import contact_release_witness_base as _base\n'
            'from contact_release_margin import derive_witness\n'
            'MotionWitness, ReleaseBinding = derive_witness(_base)\n')
    shutil.copy2(Path(__file__).with_name('contact_release_margin.py'),destination/'contact_release_margin.py')
    index=destination/'SOURCE-SHA256.txt'
    index.rename(destination/'EVENT-SUPERVISOR-PARENT-SHA256.txt')
    with index.open('x') as f:
        for p in sorted(destination.rglob('*')):
            if p.is_file() and p!=index:
                f.write(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+str(p.relative_to(destination))+'\n')
