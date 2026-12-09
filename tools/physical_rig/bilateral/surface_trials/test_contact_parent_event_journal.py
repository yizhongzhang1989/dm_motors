"""Exact frozen parent event/exception/ABC-stop prefix plus finalization tests."""
import ast
import copy
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from contact_deferred_event_journal import DeferredEventJournal
from contact_parent_event_journal import transform, finalize_event_journal

SOURCE = Path(sys.argv.pop(1)).read_text()
CHANGED = transform(SOURCE)
TREE = ast.parse(CHANGED)
EXECUTE = next(n for n in TREE.body if isinstance(n, ast.FunctionDef) and n.name == 'execute')
EVENT = next(n for n in ast.walk(EXECUTE) if isinstance(n, ast.FunctionDef) and n.name == 'event')
CONTROL = next(n for n in EXECUTE.body if isinstance(n, ast.Try) and n.finalbody)


class Sink(io.StringIO):
    allowed = False
    writes = 0

    def write(self, text):
        if not self.allowed:
            raise AssertionError('Active path wrote a diagnostic sink')
        self.writes += 1
        return super().write(text)


class Clock:
    def __init__(self): self.t = 10.
    def monotonic(self): self.t += .0001; return self.t


def result(complete=True):
    return dict(execution_complete=complete, cleanup_errors=[], parent_stop_confirmed=True,
                producer_reaped=True, monitor_reaped=True, recorder_reaped=True)


def event_env(journal):
    env = dict(journal=journal, time=Clock(), json=json)
    exec(compile(ast.Module(body=[EVENT], type_ignores=[]), '<exact-parent-event>', 'exec'), env)
    return env


class IntegrationTests(unittest.TestCase):
    def test_only_declared_parent_regions_change(self):
        old = ast.parse(SOURCE)
        definitions = lambda t: {n.name:ast.dump(n, include_attributes=False) for n in t.body
            if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name != 'execute'}
        self.assertEqual(definitions(old), definitions(TREE))
        original = next(n for n in old.body if isinstance(n, ast.FunctionDef) and n.name == 'execute')
        prior = next(n for n in original.body if isinstance(n, ast.Try) and n.finalbody)
        # Original stop/tail/reap/teardown sequence is byte/AST preserved; only
        # a final diagnostic call is added after all original work.
        new_final = [n for n in CONTROL.finalbody if not (isinstance(n, ast.Expr) and
            isinstance(n.value, ast.Call) and isinstance(n.value.func, ast.Name) and
            n.value.func.id == 'finalize_event_journal')]
        self.assertEqual(ast.dump(ast.Module(body=prior.finalbody,type_ignores=[])),
                         ast.dump(ast.Module(body=new_final,type_ignores=[])))
        self.assertEqual(ast.dump(prior.handlers[0]), ast.dump(CONTROL.handlers[0]))
        with self.assertRaises(ValueError): transform(CHANGED)

    def test_exact_event_function_writes_only_after_cleanup(self):
        sinks = Sink(), Sink(); journal = DeferredEventJournal(*sinks)
        env = event_env(journal)
        for i in range(1000): env['event']('MONITOR_PING', sequence=i, sent_time=i*.05)
        self.assertEqual([s.writes for s in sinks], [0, 0])
        for sink in sinks: sink.allowed = True
        r = result(); finalize_event_journal(journal, r)
        self.assertTrue(r['execution_complete'])
        rows = [json.loads(v) for v in sinks[0].getvalue().splitlines()]
        self.assertEqual([r['sequence'] for r in rows], list(range(1000)))
        self.assertEqual(sinks[0].getvalue(), sinks[1].getvalue())

    def test_overflow_executes_exact_terminal_handler_and_ABC_disable_prefix(self):
        sinks = Sink(), Sink(); journal = DeferredEventJournal(*sinks, max_events=1)
        env = event_env(journal); env['event']('FIRST')
        calls = []
        class Off:
            def begin(self, fence, counts, axes): calls.append(('begin', tuple(axes)))
            def begin_axis(self, *args): calls.append(('begin_axis', args))
        class Request:
            OPERATION = 1; DISABLE = 2
            def __init__(self, **kw): self.__dict__.update(kw); self.header = NS(stamp=None)
        env.update(result=result(False), prep_diagnostic=dict(failure_seen_at=None, frozen=False),
            monitor=NS(), terminal=None, monitor_send=lambda kind: calls.append(('monitor',kind)),
            pump_timing={}, feedback={a:NS(feedback_count=50) for a in (1,2,3)},
            finish_sent=False, off=Off(), start_future=None, hb_future=None, enable_future=None,
            c_fd_future=None, start_sent=None, hb_sent=None, enable_actual=None, c_fd_actual=None,
            MotorRequest=Request, node=NS(get_clock=lambda:NS(now=lambda:NS(to_msg=lambda:None))),
            publishers={a:NS(publish=lambda msg,a=a:calls.append(('FD',a))) for a in (1,2,3)},
            producer=NS(send=lambda data:calls.append(('producer',data))), c=dict(session='test'),
            hashlib=__import__('hashlib'))
        # Exercise original except handler and finally through immediate ABC FD
        # and producer ABORT. Later waits/reaping are AST-identical above.
        prefix = []
        for node in CONTROL.finalbody:
            if isinstance(node, ast.FunctionDef) and node.name == 'watch_cleanup': break
            prefix.append(node)
        attempt = ast.Try(body=ast.parse("event('OVERFLOW')").body,
                          handlers=copy.deepcopy(CONTROL.handlers), orelse=[], finalbody=prefix)
        fn = ast.FunctionDef(name='exercise', args=ast.arguments(posonlyargs=[],args=[],kwonlyargs=[],
            kw_defaults=[],defaults=[]), body=[attempt], decorator_list=[])
        module = ast.fix_missing_locations(ast.Module(body=[fn],type_ignores=[]))
        exec(compile(module,'<exact-parent-stop-prefix>','exec'),env);env['exercise']()
        self.assertEqual([x for x in calls if x[0]=='FD'], [('FD',1),('FD',2),('FD',3)])
        self.assertIn(('monitor','ABORT'), calls)
        self.assertGreater(calls.index(('producer','ABORT\n')), calls.index(('FD',3)))
        self.assertIn('capacity exceeded',env['result']['failure'])
        self.assertEqual([s.writes for s in sinks], [0,0])
        for sink in sinks: sink.allowed = True
        finalize_event_journal(journal,env['result'])
        self.assertFalse(env['result']['execution_complete'])
        self.assertIsNotNone(env['result']['event_journal']['overflow'])

    def test_failed_closure_and_sink_errors_cannot_report_success(self):
        for fail in ['parent_stop_confirmed','producer_reaped','monitor_reaped','recorder_reaped','sink']:
            sinks=Sink(),Sink();journal=DeferredEventJournal(*sinks);event_env(journal)['event']('FAILURE')
            r=result()
            if fail=='sink': pass
            else:
                r[fail]=False
                for sink in sinks:sink.allowed=True
            finalize_event_journal(journal,r)
            self.assertFalse(r['execution_complete'])
            self.assertFalse(r['event_journal']['qualified'])
            if fail=='sink':self.assertTrue(r['cleanup_errors'])


if __name__ == '__main__': unittest.main()
