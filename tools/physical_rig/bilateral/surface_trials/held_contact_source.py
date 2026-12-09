"""Opt-in copies for a six-second contact hold followed by moving release.

Loading and reverse slopes, amplitude, total duration, and all physical/stop
limits stay fixed. Only copied input timing and the earliest reverse witness
move from 8 to 13 seconds. Never apply this to an existing frozen artifact.
"""
from pathlib import Path
from source_priority import replace_once

KNOT_TIMES = (0., 1., 7., 13., 19., 21., 26.)
KNOT_INDICES = (0, 500, 3500, 6500, 9500, 10500, 13000)
HELD_WINDOW = (7.5, 12.5)


def _edit(path, pairs):
    text = path.read_text()
    for old, new in pairs:
        text = replace_once(text, old, new)
    path.chmod(0o644)
    path.write_text(text)


def model(source):
    rig = Path(source) / 'probe/three_motor_rig'
    edits = {
        'contact26_wave.hpp': [('0,500,3500,4000,7000,10500,13000',
                                '0,500,3500,6500,9500,10500,13000')],
        'contact26_witness.hpp': [('if(age<8*hz)', 'if(age<13*hz)')],
        'fixture.cpp': [('go+8*PHYSICS_HZ', 'go+13*PHYSICS_HZ')],
        'contact_motion_detector.hpp': [('*now_ < go_ + 8 ||', '*now_ < go_ + 13 ||')],
        'contact_motion_margin.hpp': [('*now_ < go_ + 8 ||', '*now_ < go_ + 13 ||')],
    }
    for name, pairs in edits.items():
        _edit(rig / name, pairs)
    return list(edits)


def proofs(directory):
    root = Path(directory)
    edits = {
        'contact_release_trigger.py': [
            ('fixed8..25.9s', 'fixed13..25.9s'),
            ('self.now<self.go_time+8 or', 'self.now<self.go_time+13 or')],
        'contact_release_margin.py': [
            ('self.now<self.go_time+8 or', 'self.now<self.go_time+13 or')],
    }
    # The model auditor uses packet detectors; the hardware proof additionally
    # validates the independently presented event and its release binding.
    if (root / 'contact_release_witness_base.py').exists():
        edits['contact_release_witness_base.py'] = [
            ('go_time + 8 <= stamp', 'go_time + 13 <= stamp'),
            ('go + 8 <= now', 'go + 13 <= now')]
    for name, pairs in edits.items():
        _edit(root / name, pairs)
    return list(edits)
