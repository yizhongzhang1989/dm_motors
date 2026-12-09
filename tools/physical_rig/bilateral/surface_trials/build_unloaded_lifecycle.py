"""Bind existing disabled transition/audit logic to immutable runtime data.

No template is imported or executed. Replacements are exact and enumerated;
all wire, startup chronology, process retirement, scheduling and STOP logic is
retained. A separate qualification must precede any physical invocation.
"""
import ast
import json
from pathlib import Path
import shutil
from build_unloaded_runtime import reference


def build(*,workspace,output):
    workspace,output=Path(workspace),Path(output)
    output.mkdir()
    inputs=[];changes=[];outputs=[]
    for name in ('unloaded_lifecycle_context.py','unloaded_runtime_context.py','b_positioning_profile.py'):
        path=Path(__file__).with_name(name);inputs.append(reference(path))
        shutil.copyfile(path,output/name);outputs.append(reference(output/name))
    for old,new in [('session1589_actual_driver_scheduling001.py','candidate_scheduling.py'),
                    ('session1589post_actual_driver_scheduling001.py','normal_scheduling.py'),
                    ('session1590b-negative-entry001/rtkit_budget1377.py','rtkit_budget.py')]:
        source=workspace/old;inputs.append(reference(source));shutil.copyfile(source,output/new)
        outputs.append(reference(output/new))
    for purpose,label,wrapper in [('startup','session1589','root_session1587post1_ABC_native_observer_support'),
                                  ('restoration','session1589post','root_session1589_ABC_native_observer_support')]:
        for kind in ('transition','finalize'):
            path=workspace/(label+'_'+kind+'_restore001.py');inputs.append(reference(path))
            original=path.read_text();text=original;edits=[]
            def replace(old,new,count=1):
                nonlocal text
                if text.count(old)!=count:raise ValueError('Unrecognized lifecycle template: '+old[:100])
                text=text.replace(old,new)
                edits.append(dict(old=old,new=new,count=count))
            replace('W=Path(__file__).parent;N=W.parent;sys.path[:0]=[str(W),str(N)]',
                    'import unloaded_lifecycle_context as lifecycle\n'
                    'lifecycle.prepare_imports()\n'
                    'W=lifecycle.workspace();N=W.parent;sys.path[:0]=[str(W),str(N)]\n'
                    'assert lifecycle.configuration()[\'purpose\']=='+repr(purpose))
            if kind=='transition':
                replace('import '+wrapper+' as z',"z=lifecycle.module('current_wrapper')")
                replace("sys.path.insert(0,'"+str(workspace/'session1589-physical-task001/supervisor')+"')",
                        "sys.path.insert(0,lifecycle.configuration()['supervisor'])")
                replace('import passive_entry_return26 as selected_geometry',"selected_geometry=lifecycle.geometry('selected')")
                replace('import passive_entry_return26 as physical_geometry',"physical_geometry=lifecycle.geometry('physical')")
                replace('from passive_entry_return26 import physical_bounds as position_bounds','position_bounds=physical_geometry.physical_bounds')
                replace("Q=W/'session1589-positive-direct-loaded-cycle001';sys.path.insert(0,str(Q))",
                        "Q=Path(lifecycle.configuration()['task_plan']['path']).parent")
                replace('import rtkit_budget1377 as rate',"rate=lifecycle.module('rate')")
                replace("O=W/"+repr(label+'-alloff-transition001'),"O=lifecycle.path('transition')")
                replace('def main():\n','def main():\n lifecycle.admit_transition()\n')
                replace("assert bind['no_enable']and bind['automatic_original_recovery_max']==1",
                        "assert bind['no_enable']and bind['automatic_original_recovery_max']==1\n lifecycle.check_binding(bind,plan)")
                replace("min(time.monotonic()+180.,m.read(Q/'INITIAL.json')['phase_deadline'])",
                        'lifecycle.deadline(time.monotonic())')
                replace('import '+label+'_actual_driver_scheduling001 as sched',
                        "sched=lifecycle.module("+repr('candidate_scheduling'if purpose=='startup'else'normal_scheduling')+")")
                if purpose=='startup':
                    replace('import session1587post1_actual_driver_scheduling001 as normal_sched',
                            "normal_sched=lifecycle.module('normal_scheduling')")
                replace(repr(label+'_general_restore001'),repr('unloaded_'+purpose+'_disabled_transition'))
                replace("m.MANIFEST.with_name("+repr('DEPLOYMENT.'+label+'_001.pending.json')+")",
                        "lifecycle.path('pending_manifest')")
                # All other functions, including nested wire, process and
                # startup read functions, must be identical ASTs.
                def functions(source):
                    return {n.name:ast.dump(n,include_attributes=False)for n in ast.walk(ast.parse(source))
                            if isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef))}
                before,after=functions(original),functions(text)
                assert before.keys()==after.keys()
                assert all(before[n]==after[n]for n in before if n not in('main','finalize'))
            else:
                replace('import '+label+'_actual_driver_scheduling001 as sched',
                        "sched=lifecycle.module("+repr('candidate_scheduling'if purpose=='startup'else'normal_scheduling')+")")
                replace("T=W/"+repr(label+'-alloff-transition001'),"T=lifecycle.path('transition')")
                replace("O=W/"+repr(label+'-candidate-binding001'),"O=lifecycle.path('binding')")
                replace("W/"+repr(label+'-ACTUAL-RESTORE-RUN001.json'),"lifecycle.path('receipt')",3)
                replace("(N/"+repr(wrapper+'.py')+").read_text()",
                        "Path(lifecycle.configuration()['current_wrapper']['path']).read_text()")
                replace("wrapper=N/"+repr('root_'+label+'_ABC_native_observer_support.py'),
                        "wrapper=lifecycle.path('wrapper')")
            ast.parse(text)
            # Every changed byte must be explained by these exact replacements.
            reproduced=original
            for item in edits:reproduced=reproduced.replace(item['old'],item['new'])
            assert reproduced==text
            target=output/(purpose+'_'+kind+'.py');target.write_text(text)
            outputs.append(reference(target));changes.append(dict(source=reference(path),output=reference(target),replacements=edits))
    report=dict(passed=True,source=reference(__file__),inputs=inputs,files=outputs,changes=changes,
        hardware_admission=False,physical_execution_qualified=False,
        wire_and_startup_chronology_and_retirement_functions_unchanged=True,
        original_recovery_attempt_bound_preserved=True,
        deadline_correction='Startup retains phase deadline; disabled restoration has its own180s cleanup cap',
        no_mutable_initial_dependency=True)
    (output/'BUILD.json').write_text(json.dumps(report,indent=2)+'\n')
    return report
