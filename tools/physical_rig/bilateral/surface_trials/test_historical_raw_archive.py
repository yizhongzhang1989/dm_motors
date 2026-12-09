import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import historical_raw_archive as a


class ArchiveTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.path = self.root/'trial/data/state.jsonl'
        self.path.parent.mkdir(parents=True)
        self.raw = b'{"time": 1, "state": "disabled"}\n'*1000
        self.path.write_bytes(self.raw)
        os.chmod(self.path, 0o640)
        self.before = self.path.stat()
        result = dict(execution_complete=True, failure=None, cleanup_errors=[], parent_stop_confirmed=True)
        for k in ('producer', 'monitor', 'recorder'):
            result[k+'_reaped'] = True
            result[k+'_returncode'] = 0
        def write(p, value):
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(json.dumps(value))
            return a.reference(p)
        self.write = write
        result_ref = write(self.root/'trial/result.json', result)
        self.evidence = dict(
            audit=write(self.root/'audit/result/AUDIT.json', dict(audit_passed=True,
                finite_protocol_qualified=True, ABC_stop_tail_qualified=True)),
            inputs=write(self.root/'audit/INPUTS.json', dict(trial_directory=str(self.root/'trial'),
                files={'data/state.jsonl': a.reference(self.path), 'result.json': result_ref},
                terminal_readback={'path': str(self.root/'local/AFTER-ACTUAL.json')})),
            run=write(self.root/'local/ACTUAL-RUN.json', dict(child_exit_confirmed=True, returncode=0)),
            cleanup=write(self.root/'local/CLEANUP.json', dict(fresh_ABC_disabled=True,
                trace_complete=True, controller={'pidfd_exit_observed': True})))

    def test_roundtrip_metadata_and_idempotence(self):
        manifest = a.archive_raw(self.path, self.evidence)
        self.assertFalse(self.path.exists())
        a.restore_raw(manifest)
        self.assertEqual(self.path.read_bytes(), self.raw)
        self.assertEqual(self.path.stat().st_mtime_ns, self.before.st_mtime_ns)
        self.assertEqual(self.path.stat().st_mode, self.before.st_mode)
        self.assertEqual(a.restore_raw(manifest), self.path)

    def test_wrong_raw_pin_rejected(self):
        self.path.write_bytes(self.raw+b'changed')
        with self.assertRaises(ValueError):
            a.archive_raw(self.path, self.evidence)
        self.assertTrue(self.path.exists())

    def test_historical_exit_receipt_retained_without_pidfd_claim(self):
        value = dict(fresh_ABC_disabled=True, trace_complete=True,
                     controller={'exit_observed': True})
        self.evidence['cleanup'] = self.write(Path(self.evidence['cleanup']['path']), value)
        manifest = a.archive_raw(self.path, self.evidence)
        saved = a.read_reference(json.loads(manifest.read_text())['evidence']['cleanup'])
        self.assertNotIn('pidfd_exit_observed', saved['controller'])
        a.restore_raw(manifest)

    def test_changed_evidence_rejected(self):
        Path(self.evidence['audit']['path']).write_text('{}')
        with self.assertRaises(ValueError):
            a.archive_raw(self.path, self.evidence)

    def test_failed_or_unreaped_trial_rejected(self):
        for key in ('returncode', 'child_exit_confirmed'):
            run = dict(returncode=0, child_exit_confirmed=True)
            run[key] = 1 if key == 'returncode' else False
            self.evidence['run'] = self.write(Path(self.evidence['run']['path']), run)
            with self.assertRaises(ValueError):
                a.archive_raw(self.path, self.evidence)

    def test_live_writer_rejected(self):
        with self.path.open('ab'):
            with self.assertRaisesRegex(ValueError, 'Live writer'):
                a.archive_raw(self.path, self.evidence)

    def test_hardlink_rejected(self):
        os.link(self.path, self.root/'alias')
        with self.assertRaises(ValueError):
            a.archive_raw(self.path, self.evidence)

    def test_corrupted_archive_rejected(self):
        manifest = a.archive_raw(self.path, self.evidence)
        record = json.loads(manifest.read_text())
        Path(record['archive']['path']).write_bytes(b'broken')
        with self.assertRaises(ValueError):
            a.restore_raw(manifest)
        self.assertFalse(self.path.exists())

    def test_restore_does_not_replace_other_bytes(self):
        manifest = a.archive_raw(self.path, self.evidence)
        self.path.write_bytes(b'other')
        with self.assertRaises(ValueError):
            a.restore_raw(manifest)
        self.assertEqual(self.path.read_bytes(), b'other')

    def test_source_mutation_during_compression_preserved(self):
        original = a.compressed_digest
        def mutate(path):
            answer = original(path)
            self.path.write_bytes(b'changed during compression')
            return answer
        with patch.object(a, 'compressed_digest', mutate):
            with self.assertRaises(ValueError):
                a.archive_raw(self.path, self.evidence)
        self.assertEqual(self.path.read_bytes(), b'changed during compression')
        self.assertFalse(self.path.with_name(self.path.name+'.historical-archive.json').exists())


if __name__ == '__main__':
    unittest.main()
