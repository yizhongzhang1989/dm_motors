"""Lossless plant-only archive using a terminal legacy matrix coordinator.

Legacy per-case records have no individual PID receipts. Their immutable source
uses blocking subprocess.run and joins the executor before the matrix result.
Keep that provenance explicit; never fabricate a modern per-case RUN receipt.
The archive is compatible with trace_archive.restore_trace.
"""
from pathlib import Path
import gzip,os,stat,json,hashlib
from trace_archive import digest,compressed_digest,sync_directory,write_json


def checked(ref):
    p=Path(ref['path'])
    if digest(p)!=ref['sha256']:
        raise ValueError('Terminal provenance hash changed: '+str(p))
    return json.loads(p.read_text())


def no_model_writer(binary,source,trace):
    """Reject the known producer/coordinator or a writable fd to the raw inode."""
    trace=Path(trace);st=trace.stat();checked_processes=0;opaque=[]
    for p in Path('/proc').iterdir():
        if not p.name.isdigit() or int(p.name)==os.getpid():
            continue
        try:
            if p.stat().st_uid!=os.getuid():
                continue
            args=(p/'cmdline').read_bytes().split(b'\0');checked_processes+=1
            if str(binary).encode() in args or str(source).encode() in args:
                raise ValueError('Legacy producer or coordinator is still live: '+p.name)
            try:
                descriptors=list((p/'fd').iterdir())
            except PermissionError:
                opaque.append(dict(pid=int(p.name),cmdline_sha256=hashlib.sha256((p/'cmdline').read_bytes()).hexdigest(),known_producer_or_coordinator=False,reason='same-UID descriptor table inaccessible'))
                continue
            for fd in descriptors:
                try:
                    fs=fd.stat()
                    if (fs.st_dev,fs.st_ino)!=(st.st_dev,st.st_ino):
                        continue
                    info=(p/'fdinfo'/fd.name).read_text()
                    flags=int(next(x.split()[1]for x in info.splitlines()if x.startswith('flags:')),8)
                    if flags & os.O_ACCMODE:
                        raise ValueError('Trace has a live writable descriptor: '+str(fd))
                except FileNotFoundError:
                    continue
        except (FileNotFoundError,ProcessLookupError):
            continue
    return dict(processes_checked=checked_processes,opaque_descriptor_tables=opaque,known_producer_or_coordinator_live=False,accessible_writable_trace_descriptors=0)


def archive_legacy_trace(path,proof_path):
    path=Path(path).absolute();proof_path=Path(proof_path).absolute()
    proof=json.loads(proof_path.read_text());root=Path(proof['matrix']['path']).parent
    matrix=checked(proof['matrix']);run=checked(proof['coordinator']);intent=checked(proof['matrix_intent'])
    source=proof['source'];binary=matrix['binary']
    if (path.name!='trace.csv' or path.is_symlink() or path.parent.parent!=root or
        not proof['blocking_subprocess_and_join_source_reviewed'] or
        intent['script']!=source or digest(source['path'])!=source['sha256'] or
        digest(binary['path'])!=binary['sha256'] or
        run['command']!=['/usr/bin/python3',source['path']] or
        run['returncode']!=0 or run['child_exit_confirmed']is not True or
        Path('/proc',str(run['child_pid'])).exists()):
        raise ValueError('Exact terminal legacy matrix evidence required')
    selected=next((x for x in proof['cases']if x['path']==str(path)),None)
    if selected is None:
        raise ValueError('Trace not prospectively selected')
    case=checked(selected['result']);summary=checked(case['summary']);checked(case['model'])
    row=next(x for x in matrix['rows']if x['name']==path.parent.name)
    if (case!=row or case['rc']not in(0,2) or case['stop']is not True or
        summary['stop_confirmed']is not True or
        case['complete']!=summary['protocol_complete'] or
        case['axes']!=summary['axes'] or digest(path)!=selected['sha256']):
        raise ValueError('Case/summary/trace terminal binding differs')
    before=path.stat()
    if not stat.S_ISREG(before.st_mode) or before.st_nlink!=1:
        raise ValueError('One unaliased regular trace required')
    process_count=no_model_writer(binary['path'],source['path'],path)
    archive=path.with_suffix('.csv.gz');temporary=path.with_suffix('.csv.gz.tmp')
    manifest=path.with_suffix('.csv.archive.json');complete=path.with_suffix('.csv.archive-complete.json')
    if any(p.exists()for p in [archive,temporary,manifest,complete]):
        raise FileExistsError('Archive paths must be new')
    created=False
    try:
        with temporary.open('xb')as destination:
            created=True
            with gzip.GzipFile(filename='',mode='wb',fileobj=destination,compresslevel=6,mtime=0)as zipped:
                with path.open('rb')as src:
                    for block in iter(lambda:src.read(1024*1024),b''):zipped.write(block)
            destination.flush();os.fsync(destination.fileno())
        raw_hash=digest(path)
        if raw_hash!=selected['sha256']or compressed_digest(temporary)!=(raw_hash,before.st_size):
            raise ValueError('Full decoded stream verification failed')
        after=path.stat()
        if (after.st_ino,after.st_size,after.st_mtime_ns,after.st_nlink)!=(before.st_ino,before.st_size,before.st_mtime_ns,1):
            raise ValueError('Trace changed while archiving')
        process_after=no_model_writer(binary['path'],source['path'],path)
        os.link(temporary,archive);temporary.unlink();sync_directory(path.parent)
        record=dict(original=dict(path=str(path),sha256=raw_hash,size=before.st_size,mode=stat.S_IMODE(before.st_mode),mtime_ns=before.st_mtime_ns),archive=dict(path=str(archive),sha256=digest(archive),size=archive.stat().st_size),coordinator=proof['coordinator'],source=source,case_result=selected['result'],proof=dict(path=str(proof_path),sha256=digest(proof_path)),process_access_before=process_count,process_access_after=process_after,decoded_stream_verified=True,scope='Legacy offline plant trace only. Blocking subprocess.run plus joined executor and terminal coordinator, exact matrix/case/summary agreement, no live known producer or accessible writable raw fd. Inaccessible same-UID descriptor tables are explicitly recorded, not claimed inspected; coordinator/source proof and full byte-stability check remain mandatory. Individual case PID is not recorded. Restore exact bytes using trace_archive.restore_trace; sidecars and original result refs unchanged.')
        write_json(manifest,record);path.unlink();sync_directory(path.parent)
        write_json(complete,dict(manifest=dict(path=str(manifest),sha256=digest(manifest)),original_removed=True,bytes_saved=before.st_size-archive.stat().st_size))
        return manifest
    finally:
        if created and temporary.exists():temporary.unlink()
