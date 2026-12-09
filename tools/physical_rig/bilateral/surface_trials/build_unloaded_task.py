"""Freeze the existing IDLE, outer STOP and paired-entry reader programs.

Only task bindings are substituted. The original controller readback, raw
observers, finite parent timeouts, STOP and owned-process cleanup are retained.
This builder does not import ROS, inspect the rig or start a process.
"""
import ast
from pathlib import Path
import shutil

from build_unloaded_runtime import reference,functions
from prepare_unloaded_profile import put


def once(text,old,new):
    if text.count(old)!=1:raise ValueError('Expected one source binding: '+old[:100])
    return text.replace(old,new)


def line(text,prefix,new):
    matches=[s for s in text.splitlines()if s.startswith(prefix)]
    if len(matches)!=1:raise ValueError('Expected one binding line: '+prefix)
    return once(text,matches[0],new)


def header(text,stage):
    text=line(text,'D=Path(',
        "import unloaded_task_context as context\ncontext.prepare_imports();context.admit("+repr(stage)+")\n"
        "D=context.task_directory();W=context.workspace();N=W.parent;S=context.supervisor()")
    text=line(text,'import root_session',"z=context.current_wrapper()")
    return text


def build(*,active_task,passive_task,output):
    output=Path(output);active_task=Path(active_task);passive_task=Path(passive_task)
    if output.exists():raise ValueError('New owner bundle required')
    output.mkdir(parents=True)
    source=Path(__file__).parent;inputs=[];comparisons=[]
    idle=active_task/'launch_idle005.py';original=idle.read_text();text=header(original,'idle')
    text=once(text,"sys.path[:0]=[str(S),str(N)]\n",'')
    text=line(text,"sys.path.insert(0,'/home/robot/Documents",'')
    text=once(text,'from controller_parameter_preflight import check_bundle,require_equal',
              'from controller_parameter_preflight import require_equal')
    text=line(text,'selected_parameter_check=',"selected_parameter_check=context.expected_parameters()")
    text=line(text,"require_equal(selected_parameter_check", "require_equal(selected_parameter_check['expected_parameters'],dict(FIXED,timing_trace_file=str(context.output_directory()/'controller-timing.csv')),'imported launcher FIXED')")
    text=line(text,'m=z.m;pins=',"m=z.m;pins=read_pins();O=context.output_directory();assert not O.exists()")
    text=once(text,"native_reference=m.ref(D/'entry-reference002/RESULT.json')",
              "native_reference=context.configuration()['entry']['result']")
    text=once(text,"current_binding=m.ref(W/'session1587ab-candidate-binding001/COMPLETED.json')",
              "current_binding=context.configuration()['current_binding']")
    text=once(text,"pins=m.ref(S/'PHYSICAL-PINS.json')","pins=context.configuration()['launch_pins']")
    if functions(original)!=functions(text):raise ValueError('IDLE observation or cleanup function changed')
    (output/'launch_idle.py').write_text(text);inputs.append(reference(idle))
    comparisons.append(dict(program='launch_idle.py',functions_unchanged=True,
        changes='Task paths, wrapper, selected parameter data and output metadata only'))
    for role,root in [('active',active_task),('passive',passive_task)]:
        path=root/'run_trial.py';original=path.read_text();text=header(original,'trial')
        doc=ast.get_docstring(ast.parse(original))
        text=once(text,'"""'+doc+'"""','"""One '+role+' unloaded startup/steady/reversal task; independent outer STOP, no automatic retry."""')
        if role=='active':
            text=line(text,'m=z.m;c=',
                "m=z.m;c=m.read(D/'PARENT-CONFIG.json');validate_physical_launch(c,'parent');initial=context.entry_snapshot(z,'trial');environment=m.read(D/'environment.json');out=Path(c['output_directory']);intent_path=D/'PHYSICAL-INTENT.json'")
        else:
            text=line(text,"sys.path.insert(0,str(W/",'')
            text=line(text,'m=z.m;c=',
                "m=z.m;c=load_config(D/'PARENT-CONFIG.json');initial=z.fresh();context.verify_entry(initial);environment=m.read(D/'environment.json');out=Path(c['output']);intent_path=D/'PHYSICAL-INTENT.json'")
        text=line(text,'assert time.monotonic()+150<',"assert time.monotonic()+150<context.phase_deadline()")
        text=line(text,' m.write(intent_path,'," m.write(intent_path,context.motion_intent(command,initial,m.ref(D/'PARENT-CONFIG.json')))")
        # Include the parent itself, so a quickly exiting child with no
        # observed descendants still has a nonempty exact ownership record.
        text=once(text,"m.write(D/'PARENT-SPAWN.json',identity(parent.pid));last=0.",
                  "parent_identity=identity(parent.pid);owned[parent.pid]=parent_identity;m.write(D/'PARENT-SPAWN.json',parent_identity);last=0.")
        text=once(text,"trial='AB771'"if role=='active'else"trial='AC073'","trial=context.trial_id()")
        text=once(text," m.write(D/'ROOT-TRIAL-RESULT.json',result)",
                  " context.bind_terminal(result)\n m.write(D/'ROOT-TRIAL-RESULT.json',result)")
        if functions(original)!=functions(text):raise ValueError('Outer raw/STOP/ownership helper changed')
        (output/('run_'+role+'.py')).write_text(text);inputs.append(reference(path))
        comparisons.append(dict(program='run_'+role+'.py',functions_unchanged=True,
            raw_observer_and_stop_and_retirement_unchanged=True,
            changes='Task bindings and free-entry check; add exact parent to ownership; terminal metadata'))
    original=(active_task/'disabled_entry_reference.py').read_text()
    text=once(original,'    W=Path(__file__).resolve().parent.parent\n    validator=W/\'session315_transition001.py\'',
              "    from unloaded_entry_owner import entry_configuration\n    validator=Path(entry_configuration()['validator']['path'])")
    # Exact inverse proves that even collect differs only in the validator
    # location; the paired32/raw joins/20s/one-code checks are untouched.
    inverse=once(text,"    from unloaded_entry_owner import entry_configuration\n    validator=Path(entry_configuration()['validator']['path'])",
                 '    W=Path(__file__).resolve().parent.parent\n    validator=W/\'session315_transition001.py\'')
    assert inverse==original
    text=once(text,'def collect(destination, support, all_off, origins):',
              'def collect(destination, support, all_off, origins, *, boundary_snapshot=None):')
    text=once(text,"    before=all_off(); support.write(destination/'BEFORE.json',before)",
              "    before=(all_off() if boundary_snapshot is None else boundary_snapshot('before',all_off,destination/'before-coherence')); support.write(destination/'BEFORE.json',before)")
    text=once(text,"            after=all_off();support.write(destination/'AFTER.json',after);after_ref=support.ref(destination/'AFTER.json')",
              "            after=(all_off() if boundary_snapshot is None else boundary_snapshot('after',all_off,destination/'after-coherence'));support.write(destination/'AFTER.json',after);after_ref=support.ref(destination/'AFTER.json')")
    text=once(text,'        result=dict(passed=passed,source=support.ref(__file__),',
              '        result=dict(boundary_snapshots=None if boundary_snapshot is None else dict(boundary_snapshot.records),passed=passed,source=support.ref(__file__),')
    from paired_reader_readiness import adapt_collector
    text=adapt_collector(text)
    (output/'disabled_entry_reference.py').write_text(text)
    inputs.append(reference(active_task/'disabled_entry_reference.py'))
    comparisons.append(dict(program='disabled_entry_reference.py',
        changes='Validator/coherent boundary bindings plus complete startup channel readiness and diagnostics; paired32 body, health/freshness checks and original20s ceiling unchanged'))
    path=active_task/'free_motion_entry_reference.py'
    original=path.read_text()
    text=once(original,'from free_lower_startup_geometry import check',
              'from unloaded_entry_owner import entry_geometry\ncheck = entry_geometry().check')
    assert functions(original)==functions(text)
    (output/'free_motion_entry_reference.py').write_text(text);inputs.append(reference(path))
    comparisons.append(dict(program='free_motion_entry_reference.py',functions_unchanged=True,
        changes='Resolve the pinned geometry for explicit read-only or retained task entry scope'))
    copies=[]
    copies += [(source/name,name)for name in ('unloaded_task_context.py','unloaded_runtime_context.py',
        'unloaded_entry_owner.py','unloaded_preparation_abort.py','root_disabled_stop.py','controller_parameter_preflight.py',
        'directional_return_entry.py','passive_return_entry.py','static_held_entry.py','coherent_entry_snapshot.py',
        'static_entry_profile.py','static_disabled_geometry.py','paired_entry_boundaries.py','paired_reader_readiness.py')]
    for path,name in copies:
        shutil.copyfile(path,output/name);inputs.append(reference(path))
    for path in output.glob('*.py'):ast.parse(path.read_text())
    return put(output/'BUILD.json',dict(schema=1,passed=True,builder=reference(__file__),inputs=inputs,
        comparisons=comparisons,files=[reference(p)for p in sorted(output.glob('*.py'))],
        entry_maximum_seconds=40.,
        source_programs_constant_between_tasks=True,hardware_admission=False))
