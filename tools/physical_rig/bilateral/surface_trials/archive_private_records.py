"""Losslessly archive JSONL of terminated private AC fixtures only."""
import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path
import re


def digest(path):
    h=hashlib.sha256()
    with Path(path).open('rb')as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def sync_dir(path):
    fd=os.open(path,os.O_DIRECTORY)
    try:os.fsync(fd)
    finally:os.close(fd)


def archive(folders,output):
    output=Path(output);journal=output.with_suffix('.journal.jsonl')
    assert not output.exists() and not journal.exists()
    folders=[Path(p).resolve()for p in folders]
    for folder in folders:
        assert re.fullmatch(r'session\d+-ac-private-[a-z_0-9]+',folder.name)
        result=json.loads((folder/'RESULT.json').read_text())
        assert result['private_domain']==214 and result['hardware_admission'] is False
        assert all(type(v['returncode'])is int and not Path('/proc',str(v['pid'])).exists()
                   for v in result['records'].values())
    files=[]
    with journal.open('x')as j:
        for folder in folders:
            eligible=list((folder/'parent/data').glob('*.jsonl'))
            eligible.extend(p for p in (folder/'parent/A-commands.jsonl',folder/'parent/C-commands.jsonl')if p.exists())
            for p in sorted(eligible):
                before=p.stat();assert p.is_file() and not p.is_symlink() and before.st_nlink==1
                packed=p.with_suffix(p.suffix+'.gz');assert not packed.exists()
                original_sha=digest(p)
                with p.open('rb')as source,packed.open('xb')as destination:
                    with gzip.GzipFile(filename='',mode='wb',fileobj=destination,compresslevel=3,mtime=0)as zipped:
                        for b in iter(lambda:source.read(1024*1024),b''):zipped.write(b)
                    destination.flush();os.fsync(destination.fileno())
                h=hashlib.sha256();size=0
                with gzip.open(packed,'rb')as source:
                    for b in iter(lambda:source.read(1024*1024),b''):h.update(b);size+=len(b)
                assert (h.hexdigest(),size)==(original_sha,before.st_size)
                after=p.stat()
                assert (after.st_ino,after.st_size,after.st_mtime_ns)==(before.st_ino,before.st_size,before.st_mtime_ns)
                row=dict(original_path=str(p),decoded_sha256=original_sha,decoded_bytes=size,
                         archive_path=str(packed),archive_sha256=digest(packed),archive_bytes=packed.stat().st_size)
                j.write(json.dumps(row)+'\n');j.flush();os.fsync(j.fileno());sync_dir(p.parent);sync_dir(journal.parent)
                p.unlink();sync_dir(p.parent);files.append(row)
    with output.open('x')as f:
        json.dump(dict(source=dict(path=str(Path(__file__).resolve()),sha256=digest(__file__)),files=files,
            scope='Terminated private fixtures only. Decode gzip to original_path and verify decoded SHA before path-based audits.'),f,indent=2)
        f.write('\n');f.flush();os.fsync(f.fileno())
    sync_dir(output.parent)
    print(json.dumps(dict(files=len(files),bytes_reclaimed=sum(x['decoded_bytes']-x['archive_bytes']for x in files))))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--folders',nargs='+',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();archive(a.folders,a.output)
