"""Bind the qualified unloaded runtime to one bounded C source; no I/O."""
import ast
import json
from pathlib import Path
import shutil
from build_unloaded_runtime import reference, assign
from build_bounded_unloaded_return_source import replace_one
from prepare_unloaded_profile import put
from unloaded_runtime_context import read, checked, BOUNDED_RETURN_PROGRAM_SHA


def build(original, output, source_bundle, source_summary):
    original, output = Path(original), Path(output)
    if output.exists():
        raise ValueError('New runtime directory required')
    bundle=read(source_bundle);summary=read(source_summary)
    checked(bundle['source_binary'])
    if bundle['source_binary']['sha256'] != BOUNDED_RETURN_PROGRAM_SHA or summary['bounded_unloaded_return'] is not True:
        raise ValueError('Exact qualified bounded return source required')
    output.mkdir();inputs=[];changed=[];root=Path(__file__).parent
    for relative in ('active/supervisor','passive/supervisor','active/recorder'):
        old=original/relative;dest=output/relative;dest.mkdir(parents=True)
        for p in old.rglob('*.py'):
            if '__pycache__' in p.parts:continue
            target=dest/p.relative_to(old);target.parent.mkdir(parents=True,exist_ok=True)
            target.write_bytes(p.read_bytes());inputs.append(reference(p))
        for name in ('unloaded_runtime_context.py','bounded_unloaded_return26.py'):
            shutil.copyfile(root/name,dest/name);changed.append(reference(dest/name))
        shutil.copyfile(root/'bounded_unloaded_return_envelope.py',dest/'ab_torque120dwell_envelope.py')
        changed.append(reference(dest/'ab_torque120dwell_envelope.py'))
        # Protocol metadata changes only in the new package; original windows,
        # scheduling, STOP, control and raw recording code remain available.
        for p in dest.rglob('*.py'):
            if p.name in ('unloaded_runtime_context.py','free_burden_start_reverse26.py','bounded_unloaded_return26.py'):
                continue
            oldtext=p.read_text();text=oldtext
            text=text.replace("'fixed_free_burden_start_reverse26_v1'","'fixed_bounded_free_burden_return26_v1'")
            text=text.replace("'free_burden_start_reverse26'","'bounded_free_burden_return26'")
            if text!=oldtext:p.write_text(text)
        if relative!='passive/supervisor':
            p=dest/'active_contact26.py'
            text=p.read_text();text=replace_one(text,'from free_burden_start_reverse26 import *',
                'from free_burden_start_reverse26 import *\nfrom bounded_unloaded_return26 import target_at, entry, PROFILE_ID, PROTOCOL, FACE, P_CODE, gain_code')
            p.write_text(text)
            p=dest/'loaded_witnessed_cycle.py';text=p.read_text().replace(
                'from free_burden_start_reverse26 import entry as source_entry',
                'from bounded_unloaded_return26 import entry as source_entry')
            text=replace_one(text,'source_position_gain_code=P_CODE,',
                             "source_position_gain_schedule=r['source_gain_schedule'],")
            p.write_text(text)
            p=dest/'adaptive_loading_contract.py';text=p.read_text()
            text=replace_one(text,"return ['--guard-epoch',str(bus['epoch']),'--guard-token',clients[2]['token']]",
                "return ['--guard-epoch',str(bus['epoch']),'--guard-token',clients[2]['token'],'--bounded-unloaded-return','1']")
            p.write_text(text)
        if relative=='active/supervisor':
            p=dest/'parent_runner.DRAFT.py';text=p.read_text()
            text=assign(text,'PRODUCER_SHA',repr(BOUNDED_RETURN_PROGRAM_SHA))
            node=next(n for n in ast.parse(text).body if isinstance(n,ast.Assign) and any(isinstance(a,ast.Name) and a.id=='LOADING_IDENTITY' for a in n.targets))
            identity=ast.literal_eval(node.value)
            for key in identity:identity[key]=summary[key]
            identity.update(bounded_unloaded_return=True,bounded_reference_header_sha256=summary['bounded_reference_header_sha256'])
            text=assign(text,'LOADING_IDENTITY',repr(identity));p.write_text(text)
        if relative=='passive/supervisor':
            p=dest/'passive_current_input_p82_cycle26.py';text=p.read_text().replace(
                'from free_burden_start_reverse26 import target_at as source_target, BURDEN_WINDOWS, PROFILE_ID',
                'from bounded_unloaded_return26 import target_at as source_target, BURDEN_WINDOWS, PROFILE_ID, GAIN_TRANSITION')
            text=replace_one(text,'P_CODE,D_CODE=82,2457','P_CODE,D_CODE=246,2457')
            text=replace_one(text,'source_position_gain_code=P_CODE,',
                'source_position_gain_schedule=dict(measurement_code=246,return_code=82,quintic_transition_s=list(GAIN_TRANSITION)),')
            p.write_text(text)
            p=dest/'passive_reference_contract.py';text=p.read_text()
            text='from ab_torque120dwell_envelope import wire_allowed as bounded_wire_allowed, ANCHOR\n'+text
            text=replace_one(text,'and (v,kp,kd,ff) == (2047,82,2457,2047)',
                             'and bounded_wire_allowed((p,v,kp,kd,ff),ANCHOR)')
            p.write_text(text)
            p=dest/'passive_reference_parent.py';text=p.read_text()
            text=replace_one(text,"'--required-target-readers','4','--guard-epoch'",
                             "'--required-target-readers','4','--bounded-unloaded-return','1','--guard-epoch'")
            p.write_text(text)
    active=output/'active/supervisor';recorder=output/'active/recorder'
    pins=dict(mode='physical_bound_raw_first_v1',entry_path=str(recorder/'entry.py'),
        recorder=reference(recorder/'ab_qualified_recorder.py'),files=[reference(p)for d in (active,recorder)
        for p in sorted(d.rglob('*.py')) if not p.name.startswith('parent_runner.')])
    pins_ref=put(recorder/'ENTRY-PINS.json',pins)
    differences=[]
    for p in output.rglob('*.py'):
        ast.parse(p.read_text());old=original/p.relative_to(output)
        if not old.exists() or old.read_bytes()!=p.read_bytes():
            differences.append(dict(before=reference(old) if old.exists() else None,after=reference(p)))
    assert (recorder/'ab_qualified_recorder.py').read_bytes()==(original/'active/recorder/ab_qualified_recorder.py').read_bytes()
    return put(output/'BUILD.json',dict(passed=True,builder=reference(__file__),inputs=inputs,
        source_bundle=source_bundle,source_summary=source_summary,changes=differences,
        static_recorder_pins=pins_ref,recorder_bytes_unchanged=True,physical_admission=False,
        full_entry_qualified=False,scope='Selected source pins, nominal profile, projected request envelope and source option only; complete entry still requires qualification'))
