"""Lossless storage for audited terminal bilateral-model raw sidecars."""
import argparse
import gzip
import json
import os
from pathlib import Path
import stat

from trace_archive import digest, compressed_digest, sync_directory, write_json


def archive(path, run_path):
    path,run_path=Path(path).resolve(),Path(run_path).resolve()
    run=json.loads(run_path.read_text());command=run.get('command',[])
    if (run.get('child_exit_confirmed') is not True or run.get('returncode') not in (0,2)
            or len(command)!=5 or Path(command[0]).name!='model'
            or Path(command[3]).resolve()!=path.parent/'trace.csv'
            or path.name not in ('trace.csv.events.csv','trace.csv.rx.csv')
            or run_path!=path.parent/'RUN.json' or path.is_symlink()):
        raise ValueError('Completed finite offline-model sidecar required')
    summary=json.loads((path.parent/'trace.csv.ac-contact-summary.json').read_text())
    if not (summary.get('protocol_complete') is True and summary.get('stop_confirmed') is True):
        raise ValueError('Incomplete bilateral model')
    review=json.loads((path.parent/'RESULT.json').read_text())
    if review.get('physical_complete') is not True or 'audit' not in review:
        raise ValueError('Physical and raw audit must precede archival')
    audit=review['audit'];assert digest(audit['path'])==audit['sha256']
    proof=json.loads(Path(audit['path']).read_text())
    assert proof['sources'][path.name]==dict(path=str(path),sha256=digest(path))
    before=path.stat()
    if not stat.S_ISREG(before.st_mode) or before.st_nlink!=1:raise ValueError('Unaliased regular file required')
    packed=path.with_name(path.name+'.gz');temporary=path.with_name(path.name+'.gz.tmp')
    manifest=path.with_name(path.name+'.archive.json');complete=path.with_name(path.name+'.archive-complete.json')
    if any(p.exists()for p in (packed,temporary,manifest,complete)):raise FileExistsError('Archive paths already exist')
    with temporary.open('xb')as destination:
        with gzip.GzipFile(filename='',mode='wb',fileobj=destination,compresslevel=3,mtime=0)as zipped:
            with path.open('rb')as source:
                for block in iter(lambda:source.read(1024*1024),b''):zipped.write(block)
        destination.flush();os.fsync(destination.fileno())
    raw_hash=digest(path)
    assert compressed_digest(temporary)==(raw_hash,before.st_size)
    after=path.stat()
    assert (after.st_ino,after.st_size,after.st_mtime_ns,after.st_nlink)==(before.st_ino,before.st_size,before.st_mtime_ns,1)
    os.link(temporary,packed);temporary.unlink();sync_directory(path.parent)
    record=dict(original=dict(path=str(path),sha256=raw_hash,size=before.st_size,
                              mode=stat.S_IMODE(before.st_mode),mtime_ns=before.st_mtime_ns),
                archive=dict(path=str(packed),sha256=digest(packed),size=packed.stat().st_size),
                run=dict(path=str(run_path),sha256=digest(run_path)),decoded_stream_verified=True,
                source=dict(path=str(Path(__file__).resolve()),sha256=digest(__file__)),
                scope='Audited bilateral offline model sidecar only. Restore exact bytes before path-based audits; no hardware records archived.')
    write_json(manifest,record);path.unlink();sync_directory(path.parent)
    write_json(complete,dict(manifest=str(manifest),manifest_sha256=digest(manifest),
                            bytes_saved=before.st_size-packed.stat().st_size))
    return manifest


def restore(manifest):
    record=json.loads(Path(manifest).read_text());raw,packed=record['original'],record['archive']
    path,source=Path(raw['path']),Path(packed['path'])
    if path.name not in ('trace.csv.events.csv','trace.csv.rx.csv') or source!=path.with_name(path.name+'.gz'):
        raise ValueError('Unexpected sidecar path')
    assert digest(source)==packed['sha256'] and compressed_digest(source)==(raw['sha256'],raw['size'])
    if path.exists():
        assert not path.is_symlink() and digest(path)==raw['sha256'];return path
    temp=path.with_name(path.name+'.restore.tmp')
    with temp.open('xb')as destination,gzip.open(source,'rb')as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):destination.write(block)
        destination.flush();os.fsync(destination.fileno())
    assert digest(temp)==raw['sha256'] and temp.stat().st_size==raw['size']
    os.chmod(temp,raw['mode']);os.utime(temp,ns=(raw['mtime_ns'],raw['mtime_ns']))
    os.link(temp,path);temp.unlink();sync_directory(path.parent)
    return path


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();root=Path(a.root).resolve();rows=[]
    for run in sorted(root.glob('*/RUN.json')):
        for name in ('trace.csv.events.csv','trace.csv.rx.csv'):
            sidecar=run.parent/name
            manifest=archive(sidecar,run)
            rows.append(dict(manifest=str(manifest),sha256=digest(manifest)))
    write_json(Path(a.output),dict(root=str(root),files=rows,source=dict(path=str(Path(__file__).resolve()),sha256=digest(__file__))))
    print(json.dumps(dict(files=len(rows),bytes_saved=sum(json.loads(Path(x['manifest']).read_text())['original']['size']-
        json.loads(Path(x['manifest']).read_text())['archive']['size']for x in rows))))
