"""Freeze unchanged burden metrics and the separate preparation evidence path."""
from pathlib import Path
import shutil
import ast
from build_unloaded_runtime import reference as ref
from build_bounded_unloaded_evaluators import build as build_measurement, freeze_dependencies
from prepare_unloaded_profile import put


def build(output, workspace):
    output = Path(output); output.mkdir()
    measurement = build_measurement(output/'measurement', workspace)
    pose = output/'pose'; pose.mkdir(); root = Path(__file__).parent; inputs = []
    for name in ('audit_feedback_pose_trace.py', 'audit_feedback_pose_wire.py', 'finish_feedback_pose_preparation.py',
                 'pose_prepared_pair_entry.py', 'prepare_feedback_pose_task.py', 'feedback_pose_plan_preflight.py'):
        shutil.copyfile(root/name, pose/name); inputs.append(ref(root/name))
    freeze_dependencies(pose, root, inputs)
    for p in pose.glob('*.py'):
        ast.parse(p.read_text())
    return put(output/'BUILD.json', dict(passed=True, builder=ref(__file__), measurement=measurement,
        pose_files=[ref(p) for p in sorted(pose.iterdir()) if p.suffix in ('.py', '.json')], inputs=inputs,
        old_measurement_windows_and_limits_unchanged=True, new_pose_policy_separate=True,
        whole_package_qualified=False, hardware_admission=False))
