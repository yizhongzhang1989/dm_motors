import ast
import json
import os
from pathlib import Path
from types import SimpleNamespace
import unittest

from deferred_child_log import DeferredChildLog, finalize_child_logs, transform


class Sink:
    def __init__(self, partial=False, fail=False):
        self.calls = []
        self.data = b''
        self.partial, self.fail = partial, fail

    def write(self, data):
        self.calls.append('write')
        if self.fail:
            raise OSError('injected sink failure')
        self.data += data
        return len(data) - int(self.partial)

    def flush(self):
        self.calls.append('flush')

    def close(self):
        self.calls.append('close')


def finish(log, **overrides):
    return log.finalize(**dict(dict(control_loop_finished=True,
        stop_attempts_complete=True, physical_off=True, children_reaped=True), **overrides))


class Tests(unittest.TestCase):
    def test_exact_bytes_and_no_sink_calls_until_cleanup(self):
        sink = Sink()
        log = DeferredChildLog(sink)
        for data in [b'{"type":"START"}\n', b'bad-json\n']:
            log.write(data)
            log.flush()
        with self.assertRaises(RuntimeError):
            finish(log)
        self.assertEqual(sink.calls, [])
        log.close()
        with self.assertRaises(RuntimeError):
            finish(log, control_loop_finished=False)
        self.assertEqual(sink.calls, [])
        self.assertTrue(finish(log)['qualified'])
        self.assertEqual(sink.data, b'{"type":"START"}\nbad-json\n')
        self.assertEqual(sink.calls, ['write', 'flush', 'close'])
        with self.assertRaises(RuntimeError):
            finish(log)

    def test_byte_and_record_overflow_fail_once_and_preserve_stop_path(self):
        for limits in [dict(max_bytes=4), dict(max_records=1)]:
            sink = Sink()
            log = DeferredChildLog(sink, **limits)
            log.write(b'abc\n')
            with self.assertRaisesRegex(RuntimeError, 'capacity'):
                log.write(b'overflow\n')
            log.write(b'stop evidence still processed\n')
            self.assertEqual(sink.calls, [])
            log.close()
            report = finish(log)
            self.assertFalse(report['qualified'])
            self.assertEqual(report['suppressed_after_overflow'], 1)
            self.assertEqual(sink.data, b'abc\n')

    def test_incomplete_cleanup_retains_evidence_without_qualification(self):
        sink = Sink()
        log = DeferredChildLog(sink)
        log.write(b'failure\n')
        log.close()
        self.assertFalse(finish(log, physical_off=False)['qualified'])
        self.assertEqual(sink.data, b'failure\n')

    def test_partial_write_and_failed_sink_are_closed_and_fail_result(self):
        for option in ['partial', 'fail']:
            logs = [DeferredChildLog(Sink(**{option: True})),
                    DeferredChildLog(Sink()), DeferredChildLog(Sink())]
            for log in logs:
                log.write(b'record\n')
                log.close()
            result = dict(execution_complete=True, cleanup_errors=[], parent_stop_confirmed=True,
                          producer_reaped=True, monitor_reaped=True, recorder_reaped=True)
            finalize_child_logs(zip(('producer', 'monitor', 'recorder'),
                                    [SimpleNamespace(log=log) for log in logs]), result)
            self.assertFalse(result['execution_complete'])
            self.assertEqual(len(result['cleanup_errors']), 1)
            self.assertEqual(len(result['child_diagnostic_logs']), 3)
            self.assertTrue(all(log.sink.calls[-1] == 'close' for log in logs))
            self.assertTrue(all(log.flushed for log in logs[1:]))

    def test_actual_child_parser_partial_and_malformed_lines(self):
        path = os.environ.get('DM_CHILD_LOG_PARENT_SOURCE')
        if path is None:
            self.skipTest('Set DM_CHILD_LOG_PARENT_SOURCE to the actual parent for integration')
        source = Path(path).read_text()
        changed = transform(source)
        node = next(v for v in ast.parse(changed).body if isinstance(v, ast.ClassDef) and v.name == 'Child')

        def require(condition, message):
            if not condition:
                raise RuntimeError(message)

        ns = dict(os=os, json=json, require=require, DeferredChildLog=DeferredChildLog)
        exec(compile(ast.Module(body=[node], type_ignores=[]), path, 'exec'), ns)
        child = ns['Child'].__new__(ns['Child'])
        read_fd, write_fd = os.pipe()
        os.set_blocking(read_fd, False)
        reader = os.fdopen(read_fd, 'rb', buffering=0)
        child.process = SimpleNamespace(stdout=reader)
        sink = Sink()
        child.log = DeferredChildLog(sink)
        child.closed = child.eof = False
        child.buffer, child.rows = b'', []
        try:
            os.write(write_fd, b'{"type":"STA')
            self.assertEqual(child.drain(), [])
            os.write(write_fd, b'RT"}\n{"type":"DONE","success":true}\n')
            self.assertEqual([row['type'] for row in child.drain()], ['START', 'DONE'])
            self.assertEqual(sink.calls, [])
            os.write(write_fd, b'not-json\n')
            with self.assertRaises(json.JSONDecodeError):
                child.drain()
            self.assertEqual(sink.calls, [])
            child.log.close()
            finish(child.log)
            self.assertEqual(sink.data, b'{"type":"START"}\n{"type":"DONE","success":true}\nnot-json\n')
        finally:
            reader.close()
            os.close(write_fd)

    def test_actual_transform_retains_drain_and_all_control_functions(self):
        path = os.environ.get('DM_CHILD_LOG_PARENT_SOURCE')
        if path is None:
            self.skipTest('Set DM_CHILD_LOG_PARENT_SOURCE to the actual parent for integration')
        source = Path(path).read_text()
        changed = transform(source)
        def functions(text):
            return {node.name: ast.dump(node, include_attributes=False)
                    for node in ast.walk(ast.parse(text)) if isinstance(node, ast.FunctionDef)}
        before, after = functions(source), functions(changed)
        modified = {name for name in before if before[name] != after[name]}
        self.assertEqual(modified, {'__init__', '_execute'})
        for name in ['pump', 'drain', 'reap_child', 'native_failure', 'native_priority_drain']:
            self.assertEqual(before[name], after[name])
        with self.assertRaises(ValueError):
            transform(changed)


if __name__ == '__main__':
    unittest.main()
