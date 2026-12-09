import json
import os
import pytest
import trace_archive as archive


def fixture(tmp_path,**changes):
    p=tmp_path/'trace.csv';data=('tick,position,note\n'+'1,1.2345678901234567,接触\n'*2000).encode()
    p.write_bytes(data);side=tmp_path/'trace.csv.rx.csv';side.write_bytes(b'untouched raw sidecar\n')
    run=tmp_path/'RUN.json';r=dict(command=['/model','models.json','case.json',str(p),'0'],child_exit_confirmed=True,returncode=0);r.update(changes);run.write_text(json.dumps(r))
    return p,run,data,side


def test_full_byte_roundtrip_and_audit_sidecar_unchanged(tmp_path):
    p,run,data,side=fixture(tmp_path);before=p.stat();manifest=archive.archive_trace(p,run)
    assert not p.exists() and side.read_bytes()==b'untouched raw sidecar\n'
    assert json.loads(manifest.read_text())['original']['sha256']==__import__('hashlib').sha256(data).hexdigest()
    assert archive.restore_trace(manifest).read_bytes()==data
    assert p.stat().st_mode==before.st_mode and p.stat().st_mtime_ns==before.st_mtime_ns
    assert archive.restore_trace(manifest)==p  # Exact existing copy is safe.
    p.write_bytes(b'new data')
    with pytest.raises(ValueError,match='replace different'):archive.restore_trace(manifest)


@pytest.mark.parametrize('bad',['live','other_command','hardlink'])
def test_refuse_live_unrelated_or_aliased_trace(tmp_path,bad):
    p,run,data,_=fixture(tmp_path)
    if bad=='hardlink':os.link(p,tmp_path/'alias')
    else:
        r=json.loads(run.read_text())
        if bad=='live':r['child_exit_confirmed']=False
        else:r['command'][3]=str(tmp_path/'other.csv')
        run.write_text(json.dumps(r))
    with pytest.raises(ValueError):archive.archive_trace(p,run)
    assert p.read_bytes()==data and not p.with_suffix('.csv.gz').exists()


def test_corrupt_archive_never_restores(tmp_path):
    p,run,_,_=fixture(tmp_path);manifest=archive.archive_trace(p,run)
    with p.with_suffix('.csv.gz').open('ab') as f:f.write(b'corruption')
    with pytest.raises(ValueError,match='integrity'):archive.restore_trace(manifest)
    assert not p.exists()


def test_failed_decoded_verification_preserves_plain_copy(tmp_path,monkeypatch):
    p,run,data,_=fixture(tmp_path)
    monkeypatch.setattr(archive,'compressed_digest',lambda path:('bad',0))
    with pytest.raises(ValueError,match='decoded-byte'):archive.archive_trace(p,run)
    assert p.read_bytes()==data
    assert not p.with_suffix('.csv.gz').exists() and not p.with_suffix('.csv.gz.tmp').exists()


def test_existing_restore_temporary_is_preserved(tmp_path):
    p,run,_,_=fixture(tmp_path);manifest=archive.archive_trace(p,run)
    temporary=p.with_suffix('.csv.restore-tmp');temporary.write_bytes(b'existing work')
    with pytest.raises(FileExistsError):archive.restore_trace(manifest)
    assert temporary.read_bytes()==b'existing work'
