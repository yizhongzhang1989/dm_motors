"""Lossless storage for completed offline model plant traces.

Only trace.csv is eligible, after its exact model command has terminated.
Also accepts an exact sixth STOP-injection tick with terminal raw audit.
The full original command receipt is retained without normalization.
Event/feedback/control traces and all existing audit inputs stay untouched.
The compressed stream is reread and hashed before removing the plain copy;
the durable manifest is sufficient to restore its exact bytes after a crash.
"""
import gzip
import hashlib
import json
import os
from pathlib import Path
import stat


def digest(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return h.hexdigest()


def compressed_digest(path):
    h=hashlib.sha256();size=0
    with gzip.open(path,'rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):
            h.update(block);size+=len(block)
    return h.hexdigest(),size


def sync_directory(path):
    fd=os.open(str(path),os.O_DIRECTORY)
    try:os.fsync(fd)
    finally:os.close(fd)


def write_json(path,value):
    with Path(path).open('x') as f:
        json.dump(value,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
    sync_directory(Path(path).parent)


def archive_trace(path,run_path):
    path=Path(path).absolute();run_path=Path(run_path).absolute()
    run=json.loads(run_path.read_text())
    command=run.get('command',[])
    if (path.name!='trace.csv' or path.is_symlink() or
        run.get('child_exit_confirmed') is not True or type(run.get('returncode')) is not int or len(command)not in(5,6) or
        Path(command[0]).name!='model' or Path(command[3]).absolute()!=path):
        raise ValueError('Exact terminal offline model trace required')
    if len(command)==6:
        if command[4]!='0' or not command[5].isdigit() or int(command[5])%64 or not 3200<=int(command[5])<=864000:
            raise ValueError('Exact fixed-grid STOP injection argument required')
        review=json.loads((path.parent/'RESULT.json').read_text())
        summary=json.loads((path.parent/'trace.csv.ac-contact-summary.json').read_text())
        if not review.get('raw_audit_passed') or not summary.get('stop_confirmed'):
            raise ValueError('Terminal raw audit required before interrupted trace archival')
        if review['trace']['path']!=str(path) or review['trace']['sha256']!=digest(path):
            raise ValueError('Interrupted trace audit hash differs')
    before=path.stat()
    if not stat.S_ISREG(before.st_mode) or before.st_nlink!=1:
        raise ValueError('One unaliased regular trace required')
    archive=path.with_suffix('.csv.gz');temporary=path.with_suffix('.csv.gz.tmp')
    manifest=path.with_suffix('.csv.archive.json');complete=path.with_suffix('.csv.archive-complete.json')
    if any(p.exists()for p in [archive,temporary,manifest,complete]):
        raise FileExistsError('Archive paths must be new')
    created=False
    try:
        with temporary.open('xb') as destination:
            created=True
            with gzip.GzipFile(filename='',mode='wb',fileobj=destination,compresslevel=6,mtime=0) as zipped:
                with path.open('rb') as source:
                    for block in iter(lambda:source.read(1024*1024),b''):zipped.write(block)
            destination.flush();os.fsync(destination.fileno())
        raw_hash=digest(path)
        if compressed_digest(temporary)!=(raw_hash,before.st_size):
            raise ValueError('Compressed trace failed full decoded-byte verification')
        after=path.stat()
        if (after.st_ino,after.st_size,after.st_mtime_ns,after.st_nlink)!=(
                before.st_ino,before.st_size,before.st_mtime_ns,1):
            raise ValueError('Trace changed while archiving')
        os.link(temporary,archive);temporary.unlink();sync_directory(path.parent)
        record=dict(original=dict(path=str(path),sha256=raw_hash,size=before.st_size,
                                 mode=stat.S_IMODE(before.st_mode),mtime_ns=before.st_mtime_ns),
                    archive=dict(path=str(archive),sha256=digest(archive),size=archive.stat().st_size),
                    run=dict(path=str(run_path),sha256=digest(run_path),returncode=run.get('returncode')),
                    decoded_stream_verified=True,
                    scope='Full-resolution plant trace archived losslessly; audit sidecars untouched. Restore original bytes with restore_trace(manifest).')
        write_json(manifest,record)
        path.unlink();sync_directory(path.parent)
        write_json(complete,dict(manifest=dict(path=str(manifest),sha256=digest(manifest)),
                                 original_removed=True,bytes_saved=before.st_size-archive.stat().st_size))
        return manifest
    finally:
        if created and temporary.exists():temporary.unlink()


def restore_trace(manifest):
    record=json.loads(Path(manifest).read_text());raw=record['original'];packed=record['archive']
    path=Path(raw['path']);archive=Path(packed['path'])
    if path.name!='trace.csv' or archive!=path.with_suffix('.csv.gz'):
        raise ValueError('Unexpected archive destination')
    if digest(archive)!=packed['sha256'] or compressed_digest(archive)!=(raw['sha256'],raw['size']):
        raise ValueError('Archive integrity failure')
    if path.exists():
        if path.is_symlink() or digest(path)!=raw['sha256']:raise ValueError('Restore would replace different data')
        return path
    temporary=path.with_suffix('.csv.restore-tmp')
    created=False
    try:
        with temporary.open('xb') as destination, gzip.open(archive,'rb') as source:
            created=True
            for block in iter(lambda:source.read(1024*1024),b''):destination.write(block)
            destination.flush();os.fsync(destination.fileno())
        if digest(temporary)!=raw['sha256'] or temporary.stat().st_size!=raw['size']:
            raise ValueError('Restored bytes differ')
        os.chmod(temporary,raw['mode']);os.utime(temporary,ns=(raw['mtime_ns'],raw['mtime_ns']))
        os.link(temporary,path);temporary.unlink();sync_directory(path.parent)
        return path
    finally:
        if created and temporary.exists():temporary.unlink()
