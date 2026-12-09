"""Add one advance unload notice to the qualified pose source, without changing control.

The 26-second broker registration remains a separately named fallback. The
source's seven-second ceiling and its earlier arrival-dependent endpoint do
not change. Both independent observers must verify the notice against raw
arrival samples before accepting it; stdout alone is not physical evidence.
"""
from pathlib import Path
import shutil
from build_bounded_unloaded_return_source import replace_one
from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from unloaded_runtime_context import read, checked


def prepare(bundle_reference, output):
    bundle = read(bundle_reference)
    if (bundle.get('source_component_qualified') is not True
            or bundle['source_cpp']['sha256'] != 'e15ee3998c8e02b3652cd9b1f29b0b57804f82f79f65b271dee48e319da5853a'):
        raise ValueError('Exact qualified pose source required')
    for item in bundle.values():
        if isinstance(item, dict) and set(item) == {'path', 'sha256'}:
            checked(item)
    original = Path(bundle['source_cpp']['path']).parent.parent
    output = Path(output)
    output.mkdir()
    for name in ('source', 'common'):
        shutil.copytree(original/name, output/name)
    path = output/'source/plan_stream.cpp'
    text = path.read_text()
    text = replace_one(text, '  std::optional<pose::Proposal> pose_pending;',
                       '  std::optional<pose::Proposal> pose_pending;\n  bool pose_unload_notified=false;')
    marker = "      pose_record({'P',{},pose_pending->time,0,0,0,0});"
    text = replace_one(text, marker, marker + '''
      if(pose_control->state().phase==pose::Phase::Unload&&!pose_unload_notified) {
        // One committed state notification, a full second before withdrawal.
        // No state transition or target depends on receipt of this message.
        const auto& state=pose_control->state();
        std::cout << "{\\"type\\":\\"POSE_UNLOAD\\",\\"started\\":" << start
          << ",\\"unload_start\\":" << state.unload_start
          << ",\\"endpoint\\":" << state.unload_start+1.
          << ",\\"revision\\":" << state.revision
          << ",\\"original_a\\":" << config.pose_original_a
          << ",\\"original_c\\":" << config.pose_original_c
          << ",\\"reference\\":" << state.reference
          << ",\\"source\\":" << json(config.client)
          << ",\\"epoch\\":" << config.guard_epoch << "}" << std::endl;
        pose_unload_notified=true;
      }''')
    marker = '<< ",\\"endpoint_ns\\":" << scheduled_start_ns+(config.feedback_pose_preparation?7000000000ULL:26000000000ULL) << "}" << std::endl;'
    text = replace_one(text, marker,
        '<< ",\\"endpoint_ns\\":" << scheduled_start_ns+(config.feedback_pose_preparation?7000000000ULL:26000000000ULL)\n'
        '                  << ",\\"broker_fallback_endpoint_ns\\":" << scheduled_start_ns+26000000000ULL << "}" << std::endl;')
    path.write_text(text)
    changes = []
    for file in sorted((output/'source').rglob('*')):
        if file.is_file():
            old = original/'source'/file.relative_to(output/'source')
            if file.read_bytes() != old.read_bytes():
                changes.append(dict(before=reference(old), after=reference(file)))
    if [Path(row['after']['path']).name for row in changes] != ['plan_stream.cpp']:
        raise ValueError('Unexpected change outside the live source interface')
    return put(output/'PREPARATION.json', dict(passed=True, builder=reference(__file__),
        original_bundle=bundle_reference, changes=changes, controller_and_guard_bytes_unchanged=True,
        full_runtime_qualified=False, hardware_admission=False))
