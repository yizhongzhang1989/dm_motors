"""Small atomic handshakes on tmpfs; archive only after owned workers exit."""
import hashlib
import json
import os
from pathlib import Path
import time

WRITE_TIMINGS=[]


def directory(config):
    p=Path(config['coordination'])
    assert p.parent==Path('/dev/shm') and p.name.startswith('dm-ac-onset-')
    assert p.resolve()==p and p.is_dir() and p.stat().st_uid==os.getuid()
    assert p.stat().st_mode&0o077==0
    mounts=Path('/proc/self/mountinfo').read_text().splitlines()
    assert any(line.split(' - ')[0].split()[4]=='/dev/shm' and line.split(' - ')[1].split()[0]=='tmpfs' for line in mounts)
    return p


def write(path,value):
    p=Path(path);temporary=p.with_name(p.name+'.'+str(os.getpid())+'.tmp')
    begun=time.monotonic_ns()
    with temporary.open('x') as stream:
        opened=time.monotonic_ns();json.dump(value,stream,separators=(',',':'));dumped=time.monotonic_ns()
    closed=time.monotonic_ns()
    try:
        os.link(temporary,p);linked=time.monotonic_ns()
    finally:temporary.unlink()
    WRITE_TIMINGS.append(dict(path=str(p),begun=begun,opened=opened,dumped=dumped,closed=closed,linked=linked,finished=time.monotonic_ns()))


def archive(config):
    source=directory(config);destination=Path(config['output']);rows=[]
    for path in sorted(source.iterdir()):
        assert path.is_file() and not path.is_symlink()
        payload=path.read_bytes();target=destination/path.name
        with target.open('xb') as stream:stream.write(payload)
        digest=hashlib.sha256(payload).hexdigest()
        assert hashlib.sha256(target.read_bytes()).hexdigest()==digest
        rows.append(dict(original=str(path),path=str(target),sha256=digest))
    for row in rows:Path(row['original']).unlink()
    source.rmdir()
    return dict(passed=True,coordination=str(source),archived=rows,removed_after_owned_workers_reaped=True)
