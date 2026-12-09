"""Pinned B37 supervisor with a25mrad early displacement termination.

Only the finite displacement constant and accepted immediate predecessor hash
change. Guard limits, drive, timing, startup and stop implementations stay fixed.
Hardware direction admission still requires the complete model tail review.
"""
import hashlib
from pathlib import Path
from source_priority import replace_once

PARENT_SHA = '88662cf661b2c150a649579d6adfe5655576400a07b9e1ee4f8a1293d97ccb7a'


def install(parent, target):
    source = Path(parent).read_text()
    assert hashlib.sha256(source.encode()).hexdigest() == PARENT_SHA
    source = replace_once(source, 'duration=6., transit=.05,', 'duration=6., transit=.025,')
    source = replace_once(source,
        'hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),',
        'hashlib.sha256(Path(__file__).read_bytes()).hexdigest(), ' + repr(PARENT_SHA) + ',')
    target = Path(target)
    assert not target.exists()
    target.write_text(source)
