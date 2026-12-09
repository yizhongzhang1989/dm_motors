"""Lossless completed-model CSV archive: exact normal prefix plus XZ suffix.

Every original byte remains reconstructible. Baselines are immutable legacy
gzip archives; no existing archive is changed. Hardware recordings are outside
this format. A terminal five-argument model receipt and completed metrics are
required, and the entire reconstructed stream is hashed before plain deletion.
"""
import gzip
import hashlib
import io
import json
import lzma
import os
from pathlib import Path
import stat
from trace_archive import digest, compressed_digest, sync_directory, write_json

FORMAT='dm-model-normal-prefix-xz-v1'
NAMES=('trace.csv','trace.csv.events.csv','trace.csv.rx.csv')
_checked={}


def _immutable_gzip(ref):
    manifest=Path(ref['path'])
    if digest(manifest)!=ref['sha256']:raise ValueError('Changed base manifest')
    record=json.loads(manifest.read_text());packed=record['archive'];raw=record['original']
    path=Path(packed['path']);s=path.stat()
    key=(str(path),s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns,s.st_nlink,packed['sha256'],raw['sha256'],raw['size'])
    if key not in _checked:
        if digest(path)!=packed['sha256'] or compressed_digest(path)!=(raw['sha256'],raw['size']):
            raise ValueError('Changed or corrupt normal archive')
        _checked[key]=True
    return record


def _blocks(record):
    if record.get('format')!=FORMAT:raise ValueError('Unsupported archive format')
    base=_immutable_gzip(record['base_manifest']);prefix=record['prefix_bytes'];suffix=record['suffix']
    if type(prefix)is not int or not 0<=prefix<=base['original']['size']:
        raise ValueError('Invalid prefix length')
    if Path(base['original']['path']).name!=Path(record['original']['path']).name:
        raise ValueError('Different CSV kinds')
    if digest(suffix['path'])!=suffix['sha256']:raise ValueError('Changed suffix')
    with gzip.open(base['archive']['path'],'rb')as f:
        remaining=prefix
        while remaining:
            chunk=f.read(min(1024*1024,remaining))
            if not chunk:raise ValueError('Truncated normal prefix')
            remaining-=len(chunk);yield chunk
    with lzma.open(suffix['path'],'rb')as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):yield chunk


def decoded_digest(manifest):
    record=json.loads(Path(manifest).read_text());h=hashlib.sha256();size=0
    for block in _blocks(record):h.update(block);size+=len(block)
    return h.hexdigest(),size


def open_text(manifest):
    record=json.loads(Path(manifest).read_text());raw=b''.join(_blocks(record))
    if (hashlib.sha256(raw).hexdigest(),len(raw))!=(record['original']['sha256'],record['original']['size']):
        raise ValueError('Reconstructed CSV differs')
    return io.TextIOWrapper(io.BytesIO(raw),encoding='utf-8',newline='')


def restore(manifest,destination):
    record=json.loads(Path(manifest).read_text());destination=Path(destination)
    with destination.open('xb')as f:
        for block in _blocks(record):f.write(block)
        f.flush();os.fsync(f.fileno())
    if (digest(destination),destination.stat().st_size)!=(record['original']['sha256'],record['original']['size']):
        raise ValueError('Restored CSV differs')
    sync_directory(destination.parent);return destination


def archive(path,run_path,base_manifest,archive_dir=None):
    path=Path(path).absolute();run_path=Path(run_path).absolute();base_manifest=Path(base_manifest).absolute()
    run=json.loads(run_path.read_text());command=run.get('command',[])
    if (path.name not in NAMES or path.is_symlink() or
        run.get('child_exit_confirmed')is not True or run.get('returncode')not in(0,2) or
        len(command)!=5 or Path(command[0]).name!='model' or
        Path(command[3]).absolute()!=path.parent/'trace.csv'):
        raise ValueError('Exact terminal offline-model CSV required')
    metrics=json.loads((run_path.parent/'METRICS.json').read_text())
    if metrics.get('completed')is not True:raise ValueError('Incomplete model')
    before=path.stat()
    if not stat.S_ISREG(before.st_mode)or before.st_nlink!=1:raise ValueError('Unaliased regular input required')
    dest=Path(archive_dir).absolute()if archive_dir is not None else run_path.parent
    if not dest.is_dir():raise ValueError('Existing archive directory required')
    packed=dest/(path.name+'.suffix.xz');temporary=packed.with_name(packed.name+'.tmp')
    manifest=dest/(path.name+'.prefix-archive.json');complete=dest/(path.name+'.prefix-archive-complete.json')
    if any(p.exists()for p in(packed,temporary,manifest,complete)):raise FileExistsError('Archive paths must be new')
    ref=dict(path=str(base_manifest),sha256=digest(base_manifest));base=_immutable_gzip(ref)
    if Path(base['original']['path']).name!=path.name:raise ValueError('Different baseline CSV kind')
    prefix=0;lines=0
    with path.open('rb')as src,gzip.open(base['archive']['path'],'rb')as normal:
        while True:
            offset=src.tell();a=src.readline();b=normal.readline()
            if not a or a!=b:src.seek(offset);break
            prefix+=len(a);lines+=1
        if not lines:raise ValueError('CSV headers differ')
        with temporary.open('xb')as target:
            with lzma.LZMAFile(target,'wb',format=lzma.FORMAT_XZ,preset=6)as zipped:
                for block in iter(lambda:src.read(1024*1024),b''):zipped.write(block)
            target.flush();os.fsync(target.fileno())
    raw_hash=digest(path);after=path.stat()
    if (after.st_ino,after.st_size,after.st_mtime_ns,after.st_nlink)!=(before.st_ino,before.st_size,before.st_mtime_ns,1):
        raise ValueError('Input changed during archiving')
    os.link(temporary,packed);temporary.unlink();sync_directory(dest)
    record=dict(format=FORMAT,original=dict(path=str(path),sha256=raw_hash,size=before.st_size,
                mode=stat.S_IMODE(before.st_mode),mtime_ns=before.st_mtime_ns),
                base_manifest=ref,prefix_bytes=prefix,prefix_lines=lines,
                suffix=dict(path=str(packed),sha256=digest(packed),size=packed.stat().st_size),
                run=dict(path=str(run_path),sha256=digest(run_path)),
                source=dict(path=str(Path(__file__).resolve()),sha256=digest(__file__)),
                decoded_stream_verified=True,scope='Exact immutable normal prefix plus lossless XZ suffix; full original CSV bytes retained by reconstruction. Offline model only.')
    h=hashlib.sha256();size=0
    for block in _blocks(record):h.update(block);size+=len(block)
    if (h.hexdigest(),size)!=(raw_hash,before.st_size):raise ValueError('Full reconstruction failed')
    write_json(manifest,record);path.unlink();sync_directory(path.parent)
    write_json(complete,dict(manifest=dict(path=str(manifest),sha256=digest(manifest)),original_removed=True,
                            suffix_bytes=packed.stat().st_size,prefix_bytes=prefix))
    return manifest
