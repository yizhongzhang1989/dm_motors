"""Bind retained B root and geometry to immutable per-task inputs, without I/O."""
import ast
from pathlib import Path
import shutil
from build_unloaded_runtime import reference, functions
from prepare_unloaded_profile import put
from build_unloaded_task import once, line


def build(*, original_root, source_directory, geometry_helpers, output):
    output=Path(output);output.mkdir()
    supervisor=output/'runtime/positioning/supervisor';supervisor.mkdir(parents=True)
    owner=output/'owner';owner.mkdir()
    source_directory=Path(source_directory);tools=Path(__file__).parent
    for path in source_directory.glob('*.py'):
        shutil.copyfile(path,supervisor/path.name)
    for name in ('disabled_geometry_binding.py','inclusive_float_interval.py','frozen_native_geometry.py'):
        shutil.copyfile(Path(geometry_helpers)/name,supervisor/name)
    geometry=supervisor/'b_disabled_lifecycle_geometry.py'
    geometry.write_text('"""B-only disabled restoration geometry; no motion admission."""\n'
        'from b_near_disabled_geometry import physical_entry as entry, physical_bounds, physical_sample, TRAVEL\n')
    runtime=put(output/'runtime/BUILD.json',dict(passed=True,builder=reference(__file__),role='positioning',
        source_directory=str(source_directory),geometry_helpers=str(geometry_helpers),files=[reference(p)for p in sorted(supervisor.glob('*.py'))],hardware_admission=False))
    original=Path(original_root).read_text();text=original
    text=once(text,'One reviewed B604 physical task; outer STOP and immediate alloff restoration.',
        'One immutable B positioning task; independent outer STOP and prepared ordinary restoration.')
    text=line(text,'D=Path(',
        "import b_positioning_task_context as context\ncontext.prepare_imports();context.admit()\n"
        "_config=context.configuration();D=Path(_config['task_directory']);W=Path(_config['workspace']);N=W.parent;Q=D;T=Path(_config['tools']);S=Path(_config['supervisor'])")
    text=line(text,'import root_session', 'z=context.current_wrapper()')
    text=once(text,'from directional_geometry import entry as directional_entry, sample as directional_sample',
        'from directional_geometry import entry as directional_entry, sample as directional_sample, TRAVEL')
    text=once(text,"assert time.monotonic()+150<m.read(Q/'INITIAL.json')['hypothesis_deadline']",
        "assert time.monotonic()+150<_config['phase']['phase_deadline']")
    text=text.replace("W/'session1420b604-ACTUAL-B604-INTENT.json'","D/'PHYSICAL-INTENT.json'")
    text=once(text,"initial=z.fresh();assert initial['snapshot']['8082']['state']['absolute_position_valid']",
        "initial=z.fresh();context.verify_entry(initial);assert initial['snapshot']['8082']['state']['absolute_position_valid']")
    text=once(text,"rclpy.create_node('B604_root_stop_and_wire'", "rclpy.create_node(_config['trial_id']+'_root_stop_and_wire'")
    text=line(text,'intent=dict(', 'intent=context.intent(command,initial)')
    # Tighten only B travel to the exact selected source's .04rad bound.
    text=text.replace('(.25 if a==2 else .02)','(TRAVEL if a==2 else .02)').replace("(.25 if a=='2'else .02)","(TRAVEL if a=='2'else .02)")
    text=once(text,"dict(trial='B604',invocation=385,parent_returncode=rc", "context.terminal_metadata(dict(trial=_config['trial_id'],invocation=context.execution()['physical_invocation'],parent_returncode=rc")
    text=once(text,"full_usability_qualified=False,goal_complete=False))", "full_usability_qualified=False,goal_complete=False)))")
    text=text.replace("print('B604", "print(_config['trial_id']+'")
    text=text.replace('immediate1010 restoration required','prepared ordinary restoration required')
    # No raw decoder, request whitelist, source ownership, STOP or timing logic changes.
    comparable=original.replace('(.25 if a==2 else .02)','(TRAVEL if a==2 else .02)').replace("(.25 if a=='2'else .02)","(TRAVEL if a=='2'else .02)")
    assert functions(comparable)==functions(text)
    ast.parse(text);(owner/'run_positioning.py').write_text(text)
    for name in ('b_positioning_task_context.py','b_positioning_profile.py','unloaded_runtime_context.py',
                 'root_disabled_stop.py','static_held_entry.py','passive_return_entry.py',
                 'paired_entry_boundaries.py','coherent_entry_snapshot.py','static_entry_profile.py'):
        shutil.copyfile(tools/name,owner/name)
    return put(owner/'BUILD.json',dict(passed=True,role='positioning',builder=reference(__file__),
        original_root=reference(original_root),runtime_build=runtime,files=[reference(p)for p in sorted(owner.glob('*.py'))],
        raw_and_STOP_function_bodies_unchanged_except_tighter_B_travel=True,
        identity_and_result_binding_changes=True,hardware_admission=False))
