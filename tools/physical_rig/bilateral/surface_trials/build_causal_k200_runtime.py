"""Select the existing causal withdrawal in the K200 complete runtime.

The input knots, native source binary, controller, raw recorder and STOP logic
remain unchanged. This builds a new bundle; it never mutates an admitted one.
"""
import ast
from pathlib import Path
import shutil

from build_unloaded_runtime import reference as ref
from prepare_unloaded_profile import put
from unloaded_runtime_context import COMPLETE_K200_CAUSAL_SOURCE_SHA
import positive_k200_causal_cycle26 as source

CAUSAL_SHA = '67abc621a4845ec875a6f8d498db65707b31f8119a0a8ee2c0e3cd02b6fae5ab'


def build(*, original, causal_helpers, output):
    original, helpers, output = map(Path, (original, causal_helpers, output))
    tools = Path(__file__).parent
    profile = ref(tools/'positive_k200_causal_cycle26.py')
    if profile['sha256'] != COMPLETE_K200_CAUSAL_SOURCE_SHA:
        raise ValueError('Selected causal complete profile changed')
    if ref(helpers/'causal_input_release.py')['sha256'] != CAUSAL_SHA:
        raise ValueError('Exact retained causal detector/binding required')
    if output.exists():
        raise ValueError('New causal runtime directory required')
    inputs, differences = [], []
    for relative in ('active/supervisor', 'active/recorder'):
        before, dest = original/relative, output/relative
        dest.mkdir(parents=True)
        for path in before.rglob('*.py'):
            if '__pycache__' in path.parts:
                continue
            target = dest/path.relative_to(before)
            target.parent.mkdir(parents=True, exist_ok=True)
            text = path.read_text().replace('fixed_positive_k200_separated_complete26_v1', source.PROTOCOL)
            text = text.replace('positive_k200_separated_complete26', source.FACE)
            target.write_text(text)
            inputs.append(ref(path))
        shutil.copyfile(tools/'unloaded_runtime_context.py', dest/'unloaded_runtime_context.py')
        for name in ('active_contact26.py', 'loaded_witnessed_cycle.py'):
            shutil.copyfile(profile['path'], dest/name)
        for name in ('causal_input_release.py', 'causal_endpoint_evidence.py'):
            text = (helpers/name).read_text()
            text = text.replace('causal_positive_p82_load60_active_current26_v1', source.PROTOCOL)
            text = text.replace('positive_p82_load60_active_current26', source.FACE)
            (dest/name).write_text(text)
            inputs.append(ref(helpers/name))
        (dest/'witnessed_loaded_release.py').write_text(
            '"""Existing causal event selection; original zero/STOP guards remain."""\n'
            'from causal_input_release import Observation, ReleaseBinding, finite, PROTOCOL, WINDOWS, LIMIT, DEADLINE\n'
            'from active_contact26 import PROTOCOL as SELECTED_PROTOCOL, FACE\n'
            'assert PROTOCOL == SELECTED_PROTOCOL\n')
        # This interface is also consumed by the unchanged raw-capture auditor.
        (dest/'fixed_endpoint_evidence.py').write_text(
            '"""Selected causal endpoint or original fixed fallback evidence."""\n'
            'from causal_endpoint_evidence import verify, registered_clock_matches\n')
        for path in dest.rglob('*.py'):
            ast.parse(path.read_text())
            old = before/path.relative_to(dest)
            if not old.exists() or old.read_bytes() != path.read_bytes():
                differences.append(dict(before=ref(old) if old.exists() else None, after=ref(path)))
    active, recorder = output/'active/supervisor', output/'active/recorder'
    for name in ('parent_runner.DRAFT.py', 'monitor/stop_monitor.DRAFT.py', 'moving_unloaded_c_proof.py'):
        selected = (active/name).read_text().replace(source.PROTOCOL, 'fixed_positive_k200_separated_complete26_v1')
        selected = selected.replace(source.FACE, 'positive_k200_separated_complete26')
        if selected != (original/'active/supervisor'/name).read_text():
            raise ValueError('Retained parent/monitor/proof body changed: '+name)
    if (recorder/'ab_qualified_recorder.py').read_bytes() != (original/'active/recorder/ab_qualified_recorder.py').read_bytes():
        raise ValueError('Raw recorder changed')
    pins = put(recorder/'ENTRY-PINS.json', dict(mode='physical_bound_raw_first_v1',
        entry_path=str(recorder/'entry.py'), recorder=ref(recorder/'ab_qualified_recorder.py'),
        files=[ref(p) for root in (active, recorder) for p in sorted(root.rglob('*.py'))
               if not p.name.startswith('parent_runner.')]))
    return put(output/'BUILD.json', dict(passed=True, builder=ref(__file__), inputs=inputs,
        source_profile=profile, changes=differences, static_recorder_pins=pins,
        parent_monitor_proof_metadata_only=True, source_binary_changed=False,
        causal_selection_window=[25.55,25.9], latest_fallback_seconds=26.,
        actual_moving_input_requires_raw_evaluation=True, recorder_bytes_unchanged=True,
        full_entry_qualified=False, hardware_admission=False))
