"""Execute the selected parent's original startup prefix with non-I/O children.

The real wait/pump/phase bookkeeping executes. Only process and ROS boundaries
are replaced; no source, broker, or hardware is launched by this check.
"""
import ast
import copy
import json
import os
from pathlib import Path
import signal
import sys
import tempfile
import types


def check(parent_source, config):
    text=Path(parent_source).read_text();tree=ast.parse(text)
    function=next(n for n in tree.body if isinstance(n,ast.FunctionDef)and n.name=='run')
    trial=next(n for n in function.body if isinstance(n,ast.Try))
    source_index=next(i for i,n in enumerate(trial.body)if isinstance(n,ast.Assign)
        and any(isinstance(t,ast.Subscript)and isinstance(t.slice,ast.Constant)and t.slice.value=='source' for t in n.targets))
    function=copy.deepcopy(function);function.body=function.body[:function.body.index(next(n for n in function.body if isinstance(n,ast.Try)))]+copy.deepcopy(trial.body[:source_index+1])
    function.body.append(ast.Return(value=ast.Constant(value=True)))
    program=compile(ast.fix_missing_locations(ast.Module(body=[function],type_ignores=[])),str(parent_source),'exec')
    results=[]
    for missing in (None,'monitor','recorder','raw','fresh'):
        state=dict(clock=100.,pumps=0,spawned=[],source_started=False)
        def monotonic():state['clock']+=.001;return state['clock']
        def require(value,message):
            if not value:raise ValueError(message)
        class Observer:
            def __init__(self,*args,**kwargs):
                self.closed=False;self.proof=types.SimpleNamespace(created=monotonic(),failure=None,
                    fresh_all=lambda now:missing!='fresh' and state['pumps']>=6)
            def pump(self,strict):state['pumps']+=1
            def io_ready(self,now):return missing!='raw' and state['pumps']>=7
        class Child:
            def __init__(self,command,folder,name,environment=None):
                state['spawned'].append(name);self.name=name;self.rows=[];self.eof=False;self.process=types.SimpleNamespace(poll=lambda:None)
                if name=='source':
                    require(missing is None and state['pumps']>=7,'Source created before all independent readers')
                    state['source_started']=True
            def send(self,data):pass
            def drain(self):
                if self.name!=missing and not self.rows and state['pumps']>=(4 if self.name=='monitor'else 3):
                    row=dict(received=monotonic(),value=dict(type='READY'));self.rows.append(row);return[row]
                # The actual recorder emits heartbeat while any other reader waits.
                if self.name=='recorder' and self.rows:
                    row=dict(received=monotonic(),value=dict(type='HEARTBEAT'));self.rows.append(row);return[row]
                return[]
            def milestone(self,name):return next((r['value']for r in self.rows if r['value']['type']==name),None)
        with tempfile.TemporaryDirectory()as tmp:
            c=copy.deepcopy(config);c['output']=str(Path(tmp)/'capture')
            ns=dict(Observer=Observer,Child=Child,Path=Path,json=json,os=os,sys=sys,
                signal=types.SimpleNamespace(SIGINT=signal.SIGINT,SIGTERM=signal.SIGTERM,signal=lambda*args:None),
                time=types.SimpleNamespace(monotonic=monotonic,sleep=lambda seconds:None),
                checked_file=lambda r:Path(r['path']),require=require)
            exec(program,ns)
            try:ns['run'](c,'unused-test-config',True)
            except ValueError as error:
                if missing is None:raise
                require(not state['source_started'] and 'source'not in state['spawned'],'Source created despite missing reader')
                require(str(error)=='Fixed parent wait deadline','Unexpected boundary failure: '+str(error))
            else:require(missing is None and state['source_started'],'Missing reader did not block source')
        results.append(dict(missing=missing,source_started=state['source_started'],pumps=state['pumps']))
    return dict(passed=True,cases=results,actual_parent_startup_prefix=True,process_calls=0,hardware_calls=0)
