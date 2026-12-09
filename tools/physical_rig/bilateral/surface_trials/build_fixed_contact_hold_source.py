"""Derive one transactional C hold-reference candidate; no build or hardware I/O."""
from pathlib import Path
import shutil
from build_unloaded_runtime import reference as ref
from prepare_unloaded_profile import put
from build_bounded_unloaded_return_source import replace_one


def prepare(original, output):
    original, output = Path(original), Path(output)
    root = Path(__file__).resolve().parent
    output.mkdir()
    for name in ('source','common'):
        shutil.copytree(original/name,output/name)
    dest=output/'source'
    for name in ('bounded_contact_fixed_hold.hpp','test_bounded_contact_fixed_hold.cpp','replay_fixed_contact_hold.cpp'):
        shutil.copyfile(root/name,dest/name)
    p=dest/'plan_stream.cpp';before=p.read_text();text=before;edits=[]
    def change(old,new):
        nonlocal text
        text=replace_one(text,old,new);edits.append((old,new))
    change('#include "bounded_k200_contact_plan.hpp"',
           '#include "bounded_k200_contact_plan.hpp"\n#include "bounded_contact_fixed_hold.hpp"')
    change('  bool reference_limited=false;\n  const auto check_guard=[&](rig_plan::Target &target,bool preparing,bool probing) {',
           '  bool reference_limited=false;\n'
           '  surface_research::bounded_contact_fixed_hold::Reference held_reference;\n'
           '  double held_requested_reference=0.;bool held_reference_active=false;\n'
           '  const auto check_guard=[&](rig_plan::Target &target,bool preparing,bool probing,\n'
           '      double sample_elapsed,surface_research::bounded_contact_fixed_hold::Reference &proposed_reference) {')
    change('      const auto governed=bounded::govern(target.position,guard_p,guard_v,pending?std::nextafter(.006,0.):guard_age,target.kp);',
           '      const auto held=proposed_reference.govern(sample_elapsed,!preparing&&!probing,\n'
           '          target.position,guard_p,guard_v,pending?std::nextafter(.006,0.):guard_age,target.kp);\n'
           '      const auto governed=held.output;\n'
           '      held_requested_reference=held.requested;held_reference_active=held.hold_active;')
    change('    const double declared_position=target.position;\n    if(!neutral) check_guard(target,preparing,probing);',
           '    const double declared_position=target.position;\n'
           '    auto proposed_reference=held_reference;\n'
           '    if(!neutral) check_guard(target,preparing,probing,sample_elapsed,proposed_reference);')
    change('    else axis.publisher->publish(message);',
           '    else {\n'
           '      axis.publisher->publish(message);\n'
           '      if(config.bounded_k200_contact) held_reference=proposed_reference;\n'
           '    }')
    change('        << ",\\\"declared_position\\\":" << declared_position',
           '        << ",\\\"fixed_contact_hold\\\":" << (config.bounded_k200_contact?"true":"false")\n'
           '        << ",\\\"held_requested_reference\\\":" << held_requested_reference\n'
           '        << ",\\\"hold_reference_active\\\":" << (!neutral&&held_reference_active?"true":"false")\n'
           '        << ",\\\"hold_reference_latched\\\":" << (held_reference.latched?"true":"false")\n'
           '        << ",\\\"hold_reference_position\\\":" << held_reference.position\n'
           '        << ",\\\"hold_reference_elapsed\\\":" << held_reference.latched_elapsed\n'
           '        << ",\\\"declared_position\\\":" << declared_position')
    change('\n    << ",\\\"bounded_k200_contact\\\":" << (config.bounded_k200_contact?"true":"false")',
           '\n    << ",\\\"fixed_contact_hold\\\":" << (config.bounded_k200_contact?"true":"false")\n'
           '    << ",\\\"hold_reference_latched\\\":" << (held_reference.latched?"true":"false")\n'
           '    << ",\\\"hold_reference_position\\\":" << held_reference.position\n'
           '    << ",\\\"hold_reference_elapsed\\\":" << held_reference.latched_elapsed\n'
           '    << ",\\\"bounded_k200_contact\\\":" << (config.bounded_k200_contact?"true":"false")')
    inverse=text
    for old,new in reversed(edits):inverse=replace_one(inverse,new,old)
    assert inverse==before
    p.write_text(text)
    p=dest/'CMakeLists.txt';text=p.read_text()
    text=replace_one(text,'file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/bounded_k200_contact.hpp" BOUNDED_REFERENCE_SHA256)',
        'file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/bounded_contact_fixed_hold.hpp" BOUNDED_REFERENCE_SHA256)')
    text+='''
add_executable(test_bounded_contact_fixed_hold test_bounded_contact_fixed_hold.cpp)
target_compile_features(test_bounded_contact_fixed_hold PRIVATE cxx_std_17)
target_compile_options(test_bounded_contact_fixed_hold PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_compile_definitions(test_bounded_contact_fixed_hold PRIVATE BOUNDED_REFERENCE_GUARD_HEADER="static_loading_guard.hpp")
add_executable(replay_fixed_contact_hold replay_fixed_contact_hold.cpp)
target_compile_features(replay_fixed_contact_hold PRIVATE cxx_std_17)
target_compile_options(replay_fixed_contact_hold PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_compile_definitions(replay_fixed_contact_hold PRIVATE BOUNDED_REFERENCE_GUARD_HEADER="static_loading_guard.hpp")
'''
    p.write_text(text)
    retained=[]
    for name in ('bounded_k200_contact.hpp','bounded_k200_contact_plan.hpp','static_loading_guard.hpp',
                 'static_raw_feedback.hpp','static_feedback_retry.hpp',
                 'plan.hpp','moving_unloaded_stream_gate.hpp'):
        assert (dest/name).read_bytes()==(original/'source'/name).read_bytes()
        retained.append(ref(dest/name))
    return put(output/'PREPARED.json',dict(passed=True,builder=ref(Path(__file__)),
        original=ref(original/'source/plan_stream.cpp'),candidate=ref(dest/'plan_stream.cpp'),
        producer_inverse_equal=True,producer_edits=[dict(before=a,after=b)for a,b in edits],
        retained=retained,hold_header=ref(dest/'bounded_contact_fixed_hold.hpp'),
        latch_commit_after_publish=True,all_original_guard_checks_retained=True,
        neutral_STOP_endpoint_and_feedback_retry_unchanged=True,hardware_admission=False))
