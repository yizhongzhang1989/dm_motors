"""Tighten the pinned B37 finite supervisor for a near-boundary positive return.

No lifecycle or guard function changes. The first 50 mrad of forward progress
ends drive; the travel guard is 0.20 rad. ROOT separately verifies the global
geometry chain and intervening bilateral motion before selecting hardware.
"""
import hashlib
from pathlib import Path
from source_priority import replace_once

PARENT_SHA = '3a22adbc684b72531a9eb547d2c3089433969bff5cb0ee50910e3638bec9f9ec'
PREVIOUS_SHA = '24ad313c2c6ebe3609d3dab912b1657f364731b6d71237f427f3ba8f10dd0db8'


def transform(source):
    if hashlib.sha256(source.encode()).hexdigest() != PARENT_SHA:
        raise ValueError('Pinned initial37 supervisor changed')
    source = replace_once(source, 'duration=6., transit=.10,', 'duration=6., transit=.05,')
    source = replace_once(source, 'maximum_travel=.32,', 'maximum_travel=.20,')
    source = replace_once(source,
        'hashlib.sha256(Path(__file__).read_bytes()).hexdigest(), SOURCE_PARENT_SHA256,',
        'hashlib.sha256(Path(__file__).read_bytes()).hexdigest(), ' + repr(PREVIOUS_SHA) + ', SOURCE_PARENT_SHA256,')
    return source


def install(parent, target):
    target = Path(target)
    assert not target.exists()
    target.write_text(transform(Path(parent).read_text()))
