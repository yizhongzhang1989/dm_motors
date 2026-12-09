"""Bind the retained fixed-endpoint runtime to one complete K200 input.

No hardware operations. The source binary, fixed 26 s withdrawal mechanism,
STOP, raw recorder and controller are retained; moving-input eligibility is
an independent raw-data requirement of the complete-cycle evaluation.
"""
import ast
from pathlib import Path
import shutil

from build_unloaded_runtime import reference, functions
from prepare_unloaded_profile import put
from unloaded_runtime_context import COMPLETE_K200_SOURCE_SHA
import positive_k200_separated_cycle26 as source


def build(original, output):
    original, output = Path(original), Path(output)
    root = Path(__file__).parent
    if output.exists():
        raise ValueError('New complete-cycle runtime directory required')
    profile = reference(root/'positive_k200_separated_cycle26.py')
    if profile['sha256'] != COMPLETE_K200_SOURCE_SHA:
        raise ValueError('Selected complete-cycle input changed')
    inputs, differences = [], []
    for relative in ('active/supervisor', 'active/recorder'):
        old, dest = original/relative, output/relative
        dest.mkdir(parents=True)
        for p in old.rglob('*.py'):
            if '__pycache__' in p.parts:
                continue
            target = dest/p.relative_to(old)
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(p.read_bytes())
            inputs.append(reference(p))
        shutil.copyfile(root/'unloaded_runtime_context.py', dest/'unloaded_runtime_context.py')
        for name in ('active_contact26.py', 'loaded_witnessed_cycle.py'):
            shutil.copyfile(profile['path'], dest/name)
        for p in dest.rglob('*.py'):
            if p.name in ('unloaded_runtime_context.py', 'active_contact26.py', 'loaded_witnessed_cycle.py'):
                continue
            oldtext = p.read_text()
            text = oldtext.replace('fixed_positive_p82_load60_loaded_release26_v1', source.PROTOCOL)
            text = text.replace('positive_p82_load60_loaded_release26', source.FACE)
            if text != oldtext:
                p.write_text(text)
        for p in dest.rglob('*.py'):
            ast.parse(p.read_text())
            previous = old/p.relative_to(dest)
            if previous.read_bytes() != p.read_bytes():
                differences.append(dict(before=reference(previous), after=reference(p)))
    active, recorder = output/'active/supervisor', output/'active/recorder'
    for name in ('parent_runner.DRAFT.py', 'monitor/stop_monitor.DRAFT.py', 'moving_unloaded_c_proof.py'):
        before = (original/'active/supervisor'/name).read_text()
        after = (active/name).read_text().replace(source.PROTOCOL, 'fixed_positive_p82_load60_loaded_release26_v1')
        after = after.replace(source.FACE, 'positive_p82_load60_loaded_release26')
        if before != after:
            raise ValueError('Runtime execution changed beyond protocol metadata: '+name)
    if (recorder/'ab_qualified_recorder.py').read_bytes() != (original/'active/recorder/ab_qualified_recorder.py').read_bytes():
        raise ValueError('Raw recorder changed')
    pins = put(recorder/'ENTRY-PINS.json', dict(mode='physical_bound_raw_first_v1',
        entry_path=str(recorder/'entry.py'), recorder=reference(recorder/'ab_qualified_recorder.py'),
        files=[reference(p) for d in (active, recorder) for p in sorted(d.rglob('*.py'))
               if not p.name.startswith('parent_runner.')]))
    return put(output/'BUILD.json', dict(passed=True, builder=reference(__file__), inputs=inputs,
        source_profile=profile, changes=differences, static_recorder_pins=pins,
        parent_monitor_proof_metadata_only=True, source_binary_changed=False,
        fixed_endpoint_seconds=26, moving_input_requires_raw_evaluation=True,
        recorder_bytes_unchanged=True, full_entry_qualified=False, hardware_admission=False))
