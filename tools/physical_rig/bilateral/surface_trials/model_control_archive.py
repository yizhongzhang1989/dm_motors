"""Lossless storage for terminal offline-model control CSVs.

This changes storage only. It does not assert controller correctness. The caller
must supply the independently completed model review; restore exact bytes before
using a path-based control-trace analysis.
"""
import gzip
import json
import os
from pathlib import Path
import stat
from trace_archive import digest, compressed_digest, sync_directory, write_json


def archive_control(path, run_path, review_path):
    path, run_path, review_path = map(lambda p: Path(p).absolute(), (path, run_path, review_path))
    run = json.loads(run_path.read_text())
    command = run.get('command', [])
    review = json.loads(review_path.read_text())
    if (path.name != 'trace.csv.control.csv' or path.is_symlink()
            or run_path != path.parent/'RUN.json'
            or run.get('child_exit_confirmed') is not True
            or run.get('returncode') not in (0, 2)
            or len(command) != 5 or Path(command[0]).name != 'model'
            or Path(command[3]).absolute() != path.parent/'trace.csv'
            or review.get('passed') is not True):
        raise ValueError('Terminal reviewed offline model control trace required')
    result = path.parent/'RESULT.json'
    matched = [r for r in review['rows'] if r['result']['path'] == str(result)]
    if len(matched) != 1 or matched[0]['result']['sha256'] != digest(result):
        raise ValueError('Exact case result missing from independent review')
    value = json.loads(result.read_text())
    if value['run'] != dict(path=str(run_path), sha256=digest(run_path)):
        raise ValueError('Reviewed run receipt changed')
    before = path.stat()
    if not stat.S_ISREG(before.st_mode) or before.st_nlink != 1:
        raise ValueError('Unaliased regular control trace required')
    packed = path.with_name(path.name+'.gz')
    temporary = path.with_name(path.name+'.gz.tmp')
    manifest = path.with_name(path.name+'.archive.json')
    complete = path.with_name(path.name+'.archive-complete.json')
    if any(p.exists() for p in (packed, temporary, manifest, complete)):
        raise FileExistsError('Archive paths already exist')
    with temporary.open('xb') as destination:
        with gzip.GzipFile(filename='', mode='wb', fileobj=destination, compresslevel=6, mtime=0) as zipped:
            with path.open('rb') as source:
                for block in iter(lambda: source.read(1048576), b''): zipped.write(block)
        destination.flush(); os.fsync(destination.fileno())
    original_hash = digest(path)
    if compressed_digest(temporary) != (original_hash, before.st_size):
        raise ValueError('Full decoded control bytes differ')
    after = path.stat()
    if (after.st_ino, after.st_size, after.st_mtime_ns, after.st_nlink) != (before.st_ino, before.st_size, before.st_mtime_ns, 1):
        raise ValueError('Control trace changed while archiving')
    os.link(temporary, packed); temporary.unlink(); sync_directory(path.parent)
    write_json(manifest, dict(
        original=dict(path=str(path), sha256=original_hash, size=before.st_size,
                      mode=stat.S_IMODE(before.st_mode), mtime_ns=before.st_mtime_ns),
        archive=dict(path=str(packed), sha256=digest(packed), size=packed.stat().st_size),
        run=dict(path=str(run_path), sha256=digest(run_path)),
        review=dict(path=str(review_path), sha256=digest(review_path)),
        source=dict(path=str(Path(__file__).resolve()), sha256=digest(__file__)),
        decoded_stream_verified=True, codec='gzip',
        scope='Offline control CSV storage only, complete bytes retained; no semantic or hardware qualification.'))
    path.unlink(); sync_directory(path.parent)
    write_json(complete, dict(manifest=dict(path=str(manifest), sha256=digest(manifest)),
                             original_removed=True, bytes_saved=before.st_size-packed.stat().st_size))
    return manifest


def restore_control(manifest):
    record = json.loads(Path(manifest).read_text())
    raw, packed = record['original'], record['archive']
    path, source = Path(raw['path']), Path(packed['path'])
    if path.name != 'trace.csv.control.csv' or source != path.with_name(path.name+'.gz'):
        raise ValueError('Unexpected control trace archive path')
    if digest(source) != packed['sha256'] or compressed_digest(source) != (raw['sha256'], raw['size']):
        raise ValueError('Archive integrity failure')
    if path.exists():
        if path.is_symlink() or digest(path) != raw['sha256']:
            raise ValueError('Restore would replace different data')
        return path
    temporary = path.with_name(path.name+'.restore.tmp')
    with temporary.open('xb') as destination, gzip.open(source, 'rb') as f:
        for block in iter(lambda: f.read(1048576), b''): destination.write(block)
        destination.flush(); os.fsync(destination.fileno())
    if digest(temporary) != raw['sha256'] or temporary.stat().st_size != raw['size']:
        raise ValueError('Restored control bytes differ')
    os.chmod(temporary, raw['mode']); os.utime(temporary, ns=(raw['mtime_ns'], raw['mtime_ns']))
    os.link(temporary, path); temporary.unlink(); sync_directory(path.parent)
    return path
