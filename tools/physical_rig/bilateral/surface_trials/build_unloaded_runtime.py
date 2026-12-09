"""Build stable runtime source bundles; no motor/process launch operations."""
import ast
import hashlib
import json
from pathlib import Path
import re
import shutil


def reference(path):
    p=Path(path).resolve()
    return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def assign(text,name,expression):
    result,count=re.subn(r'^'+re.escape(name)+r'\s*=\s*.*$',name+' = '+expression,text,flags=re.MULTILINE)
    if count!=1:raise ValueError('One explicit runtime binding required: '+name)
    ast.parse(result)
    return result


def functions(text):
    return {n.name:ast.dump(n,include_attributes=False)for n in ast.walk(ast.parse(text))
            if isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef))}


def build(*,active_source,passive_source,recorder_source,output,passive_policy='free_burden'):
    output=Path(output)
    if passive_policy not in ('free_burden','retained_directional'):
        raise ValueError('Explicit supported passive observation policy required')
    if output.exists():raise ValueError('New runtime bundle directory required')
    output.mkdir(parents=True)
    inputs=[]
    for source,dest in [(active_source,output/'active/supervisor'),(passive_source,output/'passive/supervisor'),
                        (recorder_source,output/'active/recorder')]:
        source=Path(source);dest.mkdir(parents=True)
        for p in source.rglob('*.py'):
            if '__pycache__' in p.parts:continue
            target=dest/p.relative_to(source);target.parent.mkdir(parents=True,exist_ok=True)
            target.write_bytes(p.read_bytes());inputs.append(reference(p))
    active=output/'active/supervisor';passive=output/'passive/supervisor';recorder=output/'active/recorder'
    # Recorder support code must be the same current implementation as its
    # parent, not an earlier copied contract. The recorder itself is unchanged.
    for p in active.glob('*.py'):
        if p.name not in ('parent_runner.DRAFT.py','entry.py','ab_qualified_recorder.py'):
            shutil.copyfile(p,recorder/p.name)
    for root in (active,passive,recorder):
        shutil.copyfile(Path(__file__).with_name('unloaded_runtime_context.py'),root/'unloaded_runtime_context.py')
    changed=[]
    for root in (active,passive,recorder):
        p=root/'ab_torque120dwell_envelope.py';original=p.read_text();text=original
        text='from unloaded_runtime_context import profile as runtime_profile\n'+text
        for name,value in [('ANCHOR',"runtime_profile()['anchor']"),('DISTANCE',"runtime_profile()['clearance']"),
                           ('PLAN_SHA',"runtime_profile()['plan']['sha256']"),('_path',"Path(runtime_profile()['plan']['path'])")]:
            text=assign(text,name,value)
        assert functions(original)==functions(text)
        p.write_text(text);changed.append(reference(p))
    if passive_policy=='free_burden':
        p=passive/'passive_current_input_p82_cycle26.py';original=p.read_text()
        text=assign('from unloaded_runtime_context import profile as runtime_profile\n'+original,
                    'ENTRY_ANCHOR',"runtime_profile()['anchor']")
        assert functions(original)==functions(text);p.write_text(text);changed.append(reference(p))
        # Keep finite observation timing tied to the selected source. Reject an
        # already-expiring first read session before the scheduled GO is bound.
        timing=Path(__file__).with_name('unloaded_observation_timing.py')
        shutil.copyfile(timing,passive/timing.name);inputs.append(reference(timing))
        p=passive/'passive_reference_contract.py';original=p.read_text()
        text=assign('from free_burden_start_reverse26 import PASSIVE_OBSERVATION_WINDOWS\n'
                    'from unloaded_observation_timing import verify_initial_coverage\n'+original,
                    'WINDOWS','PASSIVE_OBSERVATION_WINDOWS')
        marker='        self.schedule=dict(registration=dict(registration),arm_fence=c_arm_fence,**expected)'
        if text.count(marker)!=1:raise ValueError('Exact pre-GO schedule binding required')
        text=text.replace(marker,'        verify_initial_coverage(self.windows,r.start_ns*1e-9)\n'+marker)
        before,after=functions(original),functions(text)
        assert before.keys()==after.keys() and all(before[k]==after[k]for k in before if k!='bind_schedule')
        p.write_text(text);changed.append(reference(p))
        p=passive/'passive_reference_io.py';original=p.read_text()
        needle='duration=session_duration(2.)'
        if original.count(needle)!=1:raise ValueError('Exact actual passive request builder required')
        text='from unloaded_observation_timing import next_session_duration\n'+original.replace(
            needle,'duration=next_session_duration(self.proof.gate.windows)')
        before,after=functions(original),functions(text)
        assert before.keys()==after.keys() and all(before[k]==after[k]for k in before if k!='request_observation')
        p.write_text(text);changed.append(reference(p))
    p=active/'monitor/stop_monitor.DRAFT.py';original=p.read_text()
    tree=ast.parse(original)
    validation=next(n for n in tree.body if isinstance(n,ast.FunctionDef)and n.name=='validate_config')
    sites=[n.comparators[0]for n in ast.walk(validation) if isinstance(n,ast.Compare)
           and ast.unparse(n.left)=="c['c_plan']" and len(n.comparators)==1 and isinstance(n.comparators[0],ast.Dict)]
    assert len(sites)==1
    old_plan=ast.get_source_segment(original,sites[0]);assert original.count(old_plan)==1
    # This executable lives in monitor/, one level below its support modules.
    # Respect its existing path bootstrap before importing a new dependency.
    # In-process imports inherit the caller's sys.path and hide this failure.
    bootstrap="sys.path.insert(0, str(Path(__file__).resolve().parents[1]))"
    if original.count(bootstrap)!=1:raise ValueError('Exact standalone monitor bootstrap required')
    text=original.replace(old_plan,"runtime_profile()['plan']").replace(
        bootstrap,bootstrap+'\nfrom unloaded_runtime_context import profile as runtime_profile',1)
    before,after=functions(original),functions(text)
    assert set(before)==set(after) and all(before[k]==after[k]for k in before if k!='validate_config')
    p.write_text(text);changed.append(reference(p))
    for root in (active,recorder):
        p=root/'trial_contract.py';original=p.read_text();text='from unloaded_runtime_context import profile as runtime_profile\n'+original
        for name,key in [('MODEL_SELECTION_SHA','model_selection'),('NODE_ELF_SHA','controller'),
                         ('NODE_SOURCE_SHA','node_source'),('NODE_SOFTWARE_SHA','node_software'),('PLAN_SHA','plan')]:
            text=assign(text,name,"runtime_profile()["+repr(key)+"]['sha256']")
        text=assign(text,'FIXED',"runtime_profile()['parameters']")
        assert functions(original)==functions(text);p.write_text(text);changed.append(reference(p))
        p=root/'physical_execution_scope.py';original=p.read_text()
        needle="return json.loads(read_ref(dict(path=str(Path(__file__).with_name('PHYSICAL-PINS.json')), sha256=PINS_SHA)))"
        if original.count(needle)!=1:raise ValueError('Exact physical pin reader expected')
        text=original.replace(needle,'from unloaded_runtime_context import launch_pins\n    return launch_pins()')
        text,count=re.subn(r'^PINS_SHA = .*\n','',text,flags=re.MULTILINE);assert count==1
        before,after=functions(original),functions(text)
        assert set(before)==set(after) and all(before[k]==after[k]for k in before if k!='read_pins')
        p.write_text(text);changed.append(reference(p))
    p=active/'parent_runner.DRAFT.py';original=p.read_text();text='from unloaded_runtime_context import profile as runtime_profile\n'+original
    for name,key in [('MODEL_AUDIT_SHA','model_audit'),('PHYSICAL_RECORDER_SHA','recorder')]:
        text=assign(text,name,"runtime_profile()["+repr(key)+"]['sha256']")
    for name,key in [('PHYSICAL_RECORDER_ENTRY','recorder_entry'),('PHYSICAL_RECORDER_PINS','recorder_pins'),('PHYSICAL_RECORDER_REVIEW','recorder_review')]:
        text=assign(text,name,"runtime_profile()["+repr(key)+"]")
    assert functions(original)==functions(text);p.write_text(text);changed.append(reference(p))
    # Source closure excludes mutable per-task data. The live graph validator
    # reads immutable launch pins and their prepared recovery separately.
    pins=dict(mode='physical_bound_raw_first_v1',entry_path=str(recorder/'entry.py'),
              recorder=reference(recorder/'ab_qualified_recorder.py'),files=[reference(p)for root in(active,recorder)
              for p in sorted(root.rglob('*.py')) if not p.name.startswith('parent_runner.')])
    (recorder/'ENTRY-PINS.json').write_text(json.dumps(pins,indent=2)+'\n')
    recorder_identical=(recorder/'ab_qualified_recorder.py').read_bytes()==(Path(recorder_source)/'ab_qualified_recorder.py').read_bytes()
    assert recorder_identical, 'Actual raw recorder must not be overwritten by a supervisor helper'
    proof=dict(passed=True,source=reference(__file__),inputs=inputs,changed=changed,
               parent_and_realtime_monitor_function_bodies_unchanged=True,
               monitor_validation_only_plan_reference_changed=True,
               passive_schedule_adds_actual_initial_read_coverage_check=passive_policy=='free_burden',
               passive_observation_policy=passive_policy,
               actual_passive_sender_uses_selected_next_window=passive_policy=='free_burden',
               physical_scope_only_pin_reader_changed=True,recorder_bytes_unchanged=recorder_identical,
               static_recorder_pins=reference(recorder/'ENTRY-PINS.json'),
               profile_manifest_required=True,launch_pin_manifest_required=True,
               source_files_unchanged_between_trials=True,full_entry_qualified=False,hardware_admission=False)
    for root in(active,passive,recorder):
        for p in root.rglob('*.py'):ast.parse(p.read_text())
    (output/'BUILD.json').write_text(json.dumps(proof,indent=2)+'\n')
    return proof
