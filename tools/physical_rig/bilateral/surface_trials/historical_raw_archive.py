"""Reversible storage of pinned, terminal, fully audited hardware JSONL.

This qualifies storage integrity only. Restore before running legacy path-based
analyses; original audit manifests are never rewritten to point at gzip files.
"""
import gzip
import json
import os
from pathlib import Path
import stat

from trace_archive import digest, compressed_digest, sync_directory, write_json


def reference(path):
    return dict(path=str(Path(path).absolute()), sha256=digest(path))


def read_reference(ref):
    if digest(ref['path']) != ref['sha256']:
        raise ValueError('Evidence reference changed')
    return json.loads(Path(ref['path']).read_text())


def no_open_writer(path):
    """Reject observable live writers; report unrelated protected processes.

    This is supplementary to terminal receipts and source identity/hash checks.
    A protected trial process is rejected, never treated as observed closed.
    """
    identity = path.stat()
    unobservable = []
    for process in Path('/proc').iterdir():
        if not process.name.isdigit():
            continue
        try:
            descriptors = list((process/'fd').iterdir())
        except FileNotFoundError:
            continue
        except PermissionError:
            try:
                command = (process/'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
            except FileNotFoundError:
                continue
            if any(word in command for word in ('dm_motor', 'record_only', 'rig_plan_stream', 'surface_trials')):
                raise ValueError('Trial process descriptors are unobservable')
            unobservable.append(dict(pid=int(process.name), command=command))
            continue
        for descriptor in descriptors:
            try:
                info = descriptor.stat()
                if (info.st_dev, info.st_ino) != (identity.st_dev, identity.st_ino):
                    continue
                flags = next(line.split()[1] for line in
                             (process/'fdinfo'/descriptor.name).read_text().splitlines()
                             if line.startswith('flags:'))
                if int(flags, 8) & os.O_ACCMODE != os.O_RDONLY:
                    raise ValueError('Live writer holds raw file')
            except FileNotFoundError:
                continue
    return unobservable


def stable_identity(path):
    value = path.lstat()
    if path.resolve() != path.absolute() or not stat.S_ISREG(value.st_mode) or value.st_nlink != 1:
        raise ValueError('Unaliased regular raw file required')
    return (value.st_dev, value.st_ino, value.st_size, value.st_mtime_ns,
            value.st_ctime_ns, value.st_mode, value.st_nlink)


def validate_evidence(path, evidence):
    audit = read_reference(evidence['audit'])
    inputs = read_reference(evidence['inputs'])
    run = read_reference(evidence['run'])
    cleanup = read_reference(evidence['cleanup'])
    if not all(audit.get(k) is True for k in
               ('audit_passed', 'finite_protocol_qualified', 'ABC_stop_tail_qualified')):
        raise ValueError('Full terminal audit required')
    trial = Path(inputs['trial_directory'])
    audit_path, inputs_path = Path(evidence['audit']['path']), Path(evidence['inputs']['path'])
    terminal_dir = Path(inputs['terminal_readback']['path']).parent
    if (audit_path != inputs_path.parent/'result/AUDIT.json'
            or Path(evidence['run']['path']) != terminal_dir/'ACTUAL-RUN.json'
            or Path(evidence['cleanup']['path']) != terminal_dir/'CLEANUP.json'):
        raise ValueError('Audit and terminal evidence paths are not bound')
    if path.parent != trial/'data' or path.suffix != '.jsonl':
        raise ValueError('Only exact audited data JSONL is eligible')
    expected = inputs['files'][str(path.relative_to(trial))]
    if expected['path'] != str(path) or digest(path) != expected['sha256']:
        raise ValueError('Raw bytes do not match original audit input')
    result = read_reference(inputs['files']['result.json'])
    if (result.get('execution_complete') is not True or result.get('failure')
            or result.get('cleanup_errors') or not result.get('parent_stop_confirmed')
            or not all(result.get(k+'_reaped') and result.get(k+'_returncode') == 0
                       for k in ('producer', 'monitor', 'recorder'))
            or run.get('child_exit_confirmed') is not True or run.get('returncode') != 0
            or cleanup.get('fresh_ABC_disabled') is not True
            or cleanup.get('trace_complete') is not True
            or not any(cleanup.get('controller', {}).get(k) is True
                       for k in ('pidfd_exit_observed', 'exit_observed'))):
        raise ValueError('Completed and reaped hardware capture required')
    return expected['sha256']


def archive_raw(path, evidence):
    path = Path(path).absolute()
    before = stable_identity(path)
    expected = validate_evidence(path, evidence)
    unobservable_before = no_open_writer(path)
    packed = path.with_name(path.name+'.historical.gz')
    temporary = path.with_name(path.name+'.historical.tmp')
    manifest = path.with_name(path.name+'.historical-archive.json')
    complete = path.with_name(path.name+'.historical-complete.json')
    if any(p.exists() or p.is_symlink() for p in (packed, temporary, manifest, complete)):
        raise FileExistsError('Archive paths already exist')
    created = False
    try:
        with temporary.open('xb') as destination:
            created = True
            with gzip.GzipFile(filename='', mode='wb', fileobj=destination,
                               compresslevel=6, mtime=0) as zipped, path.open('rb') as source:
                for block in iter(lambda: source.read(1048576), b''):
                    zipped.write(block)
            destination.flush()
            os.fsync(destination.fileno())
        if compressed_digest(temporary) != (expected, before[2]):
            raise ValueError('Full decoded stream differs from original audit pin')
        if stable_identity(path) != before or digest(path) != expected:
            raise ValueError('Raw source changed while archiving')
        unobservable_after = no_open_writer(path)
        # Recheck immutable provenance before committing the replacement.
        validate_evidence(path, evidence)
        os.link(temporary, packed)
        temporary.unlink()
        sync_directory(path.parent)
        write_json(manifest, dict(schema=1,
            original=dict(path=str(path), sha256=expected, size=before[2],
                          mtime_ns=before[3], mode=stat.S_IMODE(before[5])),
            archive=dict(**reference(packed), size=packed.stat().st_size),
            evidence=evidence, source=reference(__file__), decoded_stream_verified=True,
            protected_nontrial_processes=dict(before=unobservable_before, after=unobservable_after),
            scope='Lossless historical raw storage only; restore before legacy analysis.'))
        if stable_identity(path) != before:
            raise ValueError('Raw source changed before unlink')
        path.unlink()
        sync_directory(path.parent)
        write_json(complete, dict(manifest=reference(manifest), original_removed=True,
                                  bytes_saved=before[2]-packed.stat().st_size))
        return manifest
    finally:
        if created and temporary.exists():
            temporary.unlink()


def restore_raw(manifest):
    record = json.loads(Path(manifest).read_text())
    raw, packed = record['original'], record['archive']
    path, source = Path(raw['path']), Path(packed['path'])
    if (path.parent.name != 'data' or path.suffix != '.jsonl'
            or source != path.with_name(path.name+'.historical.gz')
            or source.is_symlink() or source.resolve() != source.absolute()):
        raise ValueError('Unexpected archive destination')
    if digest(source) != packed['sha256'] or compressed_digest(source) != (raw['sha256'], raw['size']):
        raise ValueError('Archive integrity failure')
    if path.exists() or path.is_symlink():
        stable_identity(path)
        if digest(path) != raw['sha256']:
            raise ValueError('Restore would replace different data')
        return path
    temporary = path.with_name(path.name+'.historical-restore.tmp')
    created = False
    try:
        with temporary.open('xb') as destination, gzip.open(source, 'rb') as stream:
            created = True
            for block in iter(lambda: stream.read(1048576), b''):
                destination.write(block)
            destination.flush()
            os.fsync(destination.fileno())
        if digest(temporary) != raw['sha256'] or temporary.stat().st_size != raw['size']:
            raise ValueError('Restored bytes differ')
        os.chmod(temporary, raw['mode'])
        os.utime(temporary, ns=(raw['mtime_ns'], raw['mtime_ns']))
        os.link(temporary, path)
        temporary.unlink()
        sync_directory(path.parent)
        return path
    finally:
        if created and temporary.exists():
            temporary.unlink()
