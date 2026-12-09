"""Bind the qualified bounded runtime to one fixed-hold C source; no I/O."""
import ast
from pathlib import Path
import shutil
from build_unloaded_runtime import reference as ref, assign
from prepare_unloaded_profile import put
from unloaded_runtime_context import read, checked, COMPLETE_FIXED_HOLD_PROGRAM_SHA, COMPLETE_FIXED_HOLD_SOURCE_SHA
from build_bounded_unloaded_return_source import replace_one
import bounded_contact_fixed_hold26 as profile


def build(*, original, output, source_bundle):
    original, output = Path(original), Path(output)
    root = Path(__file__).parent
    bundle = read(source_bundle)
    for item in bundle.values():
        checked(item)
    if (bundle['source_binary']['sha256'] != COMPLETE_FIXED_HOLD_PROGRAM_SHA
            or bundle['profile'] != ref(root/'bounded_contact_fixed_hold26.py')
            or bundle['profile']['sha256'] != COMPLETE_FIXED_HOLD_SOURCE_SHA
            or not read(bundle['component_review'])['passed']):
        raise ValueError('Exact qualified contact source component required')
    info = read(bundle['build_info'])
    source_dir = Path(bundle['source_cpp']['path']).parent
    if output.exists():
        raise ValueError('New runtime directory required')
    inputs, differences = [], []
    for relative in ('active/supervisor', 'active/recorder'):
        old, dest = original/relative, output/relative
        dest.mkdir(parents=True)
        for p in old.rglob('*.py'):
            if '__pycache__' in p.parts:
                continue
            target = dest/p.relative_to(old)
            target.parent.mkdir(parents=True, exist_ok=True)
            text = p.read_text().replace('causal_positive_k200_bounded_complete26_v1', profile.PROTOCOL)
            text = text.replace('positive_k200_bounded_complete26', profile.FACE)
            target.write_text(text)
            inputs.append(ref(p))
        for name in ('unloaded_runtime_context.py', 'positive_k200_causal_cycle26.py', 'bounded_k200_contact26.py', 'bounded_contact_fixed_hold26.py'):
            shutil.copyfile(root/name, dest/name)
        for name in ('active_contact26.py', 'loaded_witnessed_cycle.py'):
            shutil.copyfile(root/'bounded_contact_fixed_hold26.py', dest/name)
        envelope = (root/'bounded_k200_contact_envelope.py').read_text()
        envelope = envelope.replace('COMPLETE_K200_BOUNDED_ID', 'COMPLETE_FIXED_HOLD_ID')
        envelope = envelope.replace('from bounded_k200_contact26 import', 'from bounded_contact_fixed_hold26 import')
        (dest/'ab_torque120dwell_envelope.py').write_text(envelope)
        contract = (dest/'adaptive_loading_contract.py').read_text()
        if "'--bounded-k200-contact','1'" not in contract:
            raise ValueError('Original bounded source selector missing')
        if relative == 'active/supervisor':
            p = dest/'parent_runner.DRAFT.py'
            text = p.read_text()
            node = next(n for n in ast.parse(text).body if isinstance(n, ast.Assign)
                and any(isinstance(a, ast.Name) and a.id == 'LOADING_IDENTITY' for a in n.targets))
            identity = ast.literal_eval(node.value)
            for key in ('source_sha256', 'plan_header_sha256', 'cmake_sha256'):
                identity[key] = info[key]
            # Both guards and the release gate retain their actual source bytes.
            for key, name in (('release_gate_sha256', 'moving_unloaded_stream_gate.hpp'),
                              ('static_guard_header_sha256', 'static_loading_guard.hpp'),
                              ('static_guard_feedback_header_sha256', 'static_raw_feedback.hpp')):
                if ref(source_dir/name)['sha256'] != identity[key]:
                    raise ValueError('Retained guard or release gate differs: '+name)
            identity.update(bounded_k200_contact=True, fixed_contact_hold=True,
                            bounded_reference_header_sha256=info['bounded_return_header_sha256'])
            text = assign(text, 'LOADING_IDENTITY', repr(identity))
            text = assign(text, 'PRODUCER_SHA', repr(COMPLETE_FIXED_HOLD_PROGRAM_SHA))
            p.write_text(text)
        for p in dest.rglob('*.py'):
            ast.parse(p.read_text())
            before = old/p.relative_to(dest)
            if not before.exists() or before.read_bytes() != p.read_bytes():
                differences.append(dict(before=ref(before) if before.exists() else None, after=ref(p)))
    active, recorder = output/'active/supervisor', output/'active/recorder'
    for name in ('monitor/stop_monitor.DRAFT.py', 'moving_unloaded_c_proof.py', 'withdrawal_evidence_roles.py'):
        text = (active/name).read_text().replace(profile.PROTOCOL, 'causal_positive_k200_bounded_complete26_v1')
        text = text.replace(profile.FACE, 'positive_k200_bounded_complete26')
        if text != (original/'active/supervisor'/name).read_text():
            raise ValueError('Causal observer or STOP proof body changed')
    if (recorder/'ab_qualified_recorder.py').read_bytes() != (original/'active/recorder/ab_qualified_recorder.py').read_bytes():
        raise ValueError('Raw recorder changed')
    pins = put(recorder/'ENTRY-PINS.json', dict(mode='physical_bound_raw_first_v1',
        entry_path=str(recorder/'entry.py'), recorder=ref(recorder/'ab_qualified_recorder.py'),
        files=[ref(p) for base in (active, recorder) for p in sorted(base.rglob('*.py'))
               if not p.name.startswith('parent_runner.')]))
    return put(output/'BUILD.json', dict(passed=True, builder=ref(__file__), inputs=inputs,
        source_profile=ref(root/'bounded_contact_fixed_hold26.py'), source_bundle=source_bundle,
        changes=differences, static_recorder_pins=pins, recorder_bytes_unchanged=True,
        causal_observer_and_stop_bodies_unchanged=True, source_binary_changed=True,
        full_entry_qualified=False, hardware_admission=False))
