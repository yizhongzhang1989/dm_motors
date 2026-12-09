"""Exercise the candidate's actual nested callback and unchanged stop budgets."""
import ast
from array import array
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

from contact_ab_feedback_routing import transform

SOURCE=Path(sys.argv.pop(1)).read_text()
CANDIDATE=transform(SOURCE)


class Monitor:
    def __init__(self):self.calls=[];self.fail=False
    def feedback(self,*args):
        if self.fail:raise ValueError('injected physical guard failure')
        self.calls.append(('feedback',args))
    def state(self,*args):self.calls.append(('state',args))
    def control_request(self,*args):self.calls.append(('request',args))
    def control_reply(self,*args):self.calls.append(('reply',args))
    def rx(self,*args):self.calls.append(('rx',args))
    def tx(self,*args):self.calls.append(('tx',args))
    def stop(self,*args):self.calls.append(('stop',args))


class RoutingTest(unittest.TestCase):
    def environment(self):
        env=dict(monitor=Monitor(),time=NS(monotonic=lambda:100.),array=array,
                 message_to_ordereddict=lambda v:v)
        for key in ('source_count','c_feedback_count','ab_feedback_count','main_count','wire_count'):env[key]=[0]
        main=next(n for n in ast.parse(CANDIDATE).body if isinstance(n,ast.FunctionDef) and n.name=='main')
        receive=next(n for n in main.body if isinstance(n,ast.FunctionDef) and n.name=='receive')
        exec(compile(ast.Module(body=[receive],type_ignores=[]),'<actual-candidate-receive>','exec'),env)
        return env

    def test_all_axes_reach_same_guard_once_on_their_own_counter(self):
        env=self.environment();mon=env['monitor']
        for axis,key in ((1,'ab_feedback_count'),(2,'ab_feedback_count'),(3,'c_feedback_count')):
            before={k:v[0]for k,v in env.items()if k.endswith('_count')}
            env['receive'](mon.feedback,('position',),axis)(NS(position=.125))
            self.assertEqual(mon.calls[-1],('feedback',(axis,{'position':.125},100.)))
            for name,count in before.items():self.assertEqual(env[name][0],count+(name==key))
        self.assertEqual(len(mon.calls),3)

    def test_control_state_and_wire_keep_original_routes(self):
        env=self.environment();mon=env['monitor']
        for method,axis,key in ((mon.control_reply,3,'source_count'),(mon.control_request,3,'source_count'),
                                (mon.control_reply,1,'main_count'),(mon.control_request,2,'main_count'),
                                (mon.state,1,'main_count'),(mon.state,3,'main_count'),(mon.rx,None,'wire_count'),(mon.tx,None,'wire_count')):
            before={k:v[0]for k,v in env.items()if k.endswith('_count')}
            env['receive'](method,(),*(() if axis is None else (axis,)))(NS())
            for name,count in before.items():self.assertEqual(env[name][0],count+(name==key))

    def test_ab_guard_exception_calls_stop_immediately(self):
        env=self.environment();mon=env['monitor'];mon.fail=True
        env['receive'](mon.feedback,('position',),2)(NS(position=.8))
        self.assertEqual(len(mon.calls),1);self.assertEqual(mon.calls[0][0],'stop')
        self.assertIn('injected physical guard failure',mon.calls[0][1][0])
        self.assertEqual(mon.calls[0][1][1],100.)

    def test_original_policy_definitions_identical(self):
        def policies(s):return {n.name:ast.dump(n,include_attributes=False)for n in ast.parse(s).body
                               if isinstance(n,(ast.ClassDef,ast.FunctionDef)) and n.name!='main'}
        self.assertEqual(policies(SOURCE),policies(CANDIDATE))
        self.assertIn('FinalSampleChronology',policies(CANDIDATE))
        self.assertIn('Monitor',policies(CANDIDATE))

    def test_pump_obeys_count_time_and_stop_after_callback(self):
        fn=next(n for n in ast.parse(CANDIDATE).body if isinstance(n,ast.FunctionDef) and n.name=='bounded_callbacks')
        env={};exec(compile(ast.Module(body=[fn],type_ignores=[]),'<exact-pump>','exec'),env)
        for mode,expected in [('count',6),('time',2),('stop',1),('idle',0)]:
            count=[0];clock=[0.];stop=[False]
            def spin(**kwargs):
                self.assertEqual(kwargs,{'timeout_sec':0.})
                if mode=='idle':return
                count[0]+=1
                if mode=='time':clock[0]+=.0002
                if mode=='stop':stop[0]=True
            env['bounded_callbacks'](NS(spin_once=spin),count,lambda:clock[0],6,.00025,lambda:stop[0])
            self.assertEqual(count[0],expected)

    def test_unrecognized_or_already_routed_source_rejected(self):
        for source in (CANDIDATE,SOURCE.replace('else c_feedback_count if','else changed_count if',1)):
            with self.assertRaises(ValueError):transform(source)


if __name__=='__main__':unittest.main()
