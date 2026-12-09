"""Keep the existing outer STOP owner and select explicit prepared-pair entry."""
import ast
from pathlib import Path
import shutil
from build_unloaded_runtime import reference as ref, functions
from build_bounded_unloaded_return_source import replace_one
from prepare_unloaded_profile import put
from unloaded_runtime_context import read, checked


def build(original_bundle, output):
    original = read(original_bundle)
    for item in original['files']:
        checked(item)
    before, output = Path(original_bundle['path']).parent, Path(output)
    output.mkdir()
    for p in before.glob('*.py'):
        shutil.copyfile(p, output/p.name)
    root = Path(__file__).parent
    shutil.copyfile(root/'pose_prepared_pair_entry.py', output/'pose_prepared_pair_entry.py')
    path = output/'unloaded_task_context.py'
    old = path.read_text()
    marker = "    baseline_ref=profile.get('provenance',{}).get('passive')"
    text = replace_one(old, marker, '''    from pose_prepared_pair_entry import POLICY, verify as verify_prepared
    policy=profile.get('provenance',{}).get('entry_policy')
    if policy==POLICY:
        return verify_prepared(initial,profile,configuration()['current_binding'])
    if policy is not None:
        raise ValueError('Unselected unloaded paired-entry policy')
'''+marker)
    before_functions, after_functions = functions(old), functions(text)
    if before_functions.keys() != after_functions.keys() or any(before_functions[n] != after_functions[n]
            for n in before_functions if n != 'verify_paired_baseline'):
        raise ValueError('Unexpected task owner change')
    path.write_text(text)
    for p in output.glob('*.py'):
        ast.parse(p.read_text())
    return put(output/'BUILD.json', dict(passed=True, builder=ref(__file__), original_bundle=original_bundle,
        files=[ref(p) for p in sorted(output.glob('*.py'))],
        inputs=[ref(root/'pose_prepared_pair_entry.py')], original_paired_policy_retained=True,
        outer_stop_and_owned_process_bodies_unchanged=True, hardware_admission=False))
