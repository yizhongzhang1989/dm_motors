"""Build-source overlay only; never launches a ROS node or accesses hardware."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil


def reference(path):
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def replace(text, old, new):
    if text.count(old) != 1:
        raise ValueError('Expected exactly one source anchor: '+old[:70])
    return text.replace(old, new, 1)


def prepare(original, output):
    original, output = Path(original), Path(output)
    if output.exists():
        raise ValueError('New source destination required')
    root = Path(__file__).parent
    shutil.copytree(original/'source', output/'source')
    shutil.copytree(original/'common', output/'common')
    source = output/'source'
    for name in ('bounded_unloaded_reference.hpp', 'test_bounded_unloaded_reference.cpp'):
        shutil.copy2(root/name, source/name)
    assert (source/'static_loading_guard.hpp').read_bytes() == (root/'signed_static_loading_guard.hpp').read_bytes()
    path = source/'plan_stream.cpp'
    text = path.read_text()
    text = replace(text, '#include "static_loading_guard.hpp"',
                   '#include "static_loading_guard.hpp"\n#include "bounded_unloaded_reference.hpp"')
    text = replace(text, 'bool fixed_c_endpoint{}, physical_fixed_c_endpoint{};',
                   'bool fixed_c_endpoint{}, physical_fixed_c_endpoint{}, bounded_unloaded_reference{};')
    text = replace(text, '    else if (key == "--guard-token")', '''    else if (key == "--bounded-unloaded-reference") {
      if(value!="0" && value!="1")throw std::runtime_error("Bounded unloaded reference requires 0 or 1");
      out.bounded_unloaded_reference=value=="1";
    }
    else if (key == "--guard-token")''')
    text = replace(text, '  return out;\n}\nstruct Axis', '''  if(out.bounded_unloaded_reference && !out.fixed_c_endpoint)
    throw std::runtime_error("Bounded unloaded reference requires the fixed endpoint protocol");
  return out;
}
struct Axis''')
    text = replace(text, '  const auto check_guard=[&](const rig_plan::Target &target,bool preparing,bool probing) {', '''  double reference_guard_age=0,reference_guard_bound=0;
  bool reference_limited=false;
  const auto check_guard=[&](rig_plan::Target &target,bool preparing,bool probing) {''')
    anchor = '    surface_research::require_static_feedback(target.position,target.velocity,target.kp,target.kd,target.torque,guard_p,guard_v,guard_age,config.fixed_c_endpoint && !preparing && !probing);'
    text = replace(text, anchor, '''    reference_limited=false;reference_guard_age=guard_age;reference_guard_bound=0;
    if(config.bounded_unloaded_reference) {
      namespace bounded=surface_research::bounded_unloaded_reference;
      if(target.kp!=bounded::kp || target.kd!=bounded::kd || target.velocity!=0. || target.torque!=0.)
        throw std::runtime_error("Bounded unloaded source requires exact P246 D2457 V0 FF0 request");
      const bool pending=config.fixed_c_endpoint && !preparing && !probing && guard_age>=.006 && guard_age<.008;
      const auto governed=bounded::govern(target.position,guard_p,guard_v,pending?std::nextafter(.006,0.):guard_age);
      if((preparing || probing) && governed.limited)
        throw std::runtime_error("Disabled probe and ARM target may not be clipped");
      target.position=governed.position;reference_limited=governed.limited;reference_guard_bound=governed.bound;
      // Recheck actual age after the new computation. No publication uses a
      // substituted age; the retained pending branch can only defer or fail.
      guard_age=mono()-guard_sample;
    }
'''+anchor)
    text = replace(text, '    if(!neutral) check_guard(target,preparing,probing);',
                   '    const double declared_position=target.position;\n    if(!neutral) check_guard(target,preparing,probing);')
    old = '        << ",\\\"guard_feedback_path\\\":" << feedback_path'
    text = replace(text, old, old+'''
        << ",\\\"bounded_unloaded_reference\\\":" << (config.bounded_unloaded_reference?"true":"false")
        << ",\\\"declared_position\\\":" << declared_position
        << ",\\\"reference_limited\\\":" << (reference_limited?"true":"false")
        << ",\\\"reference_guard_age\\\":" << reference_guard_age
        << ",\\\"reference_guard_bound\\\":" << reference_guard_bound''')
    old = '    << ",\\\"static_guard_enabled\\\":true,\\\"static_guard_limit\\\":0.70,\\\"static_guard_checks\\\":" << guard_checks'
    text = replace(text, old, '''    << ",\\\"bounded_unloaded_reference\\\":" << (config.bounded_unloaded_reference?"true":"false")
    << ",\\\"bounded_reference_header_sha256\\\":\\\"" << BOUNDED_REFERENCE_SHA256 << "\\\""
'''+old)
    old = '      << "\\\",\\\"compiler_id\\\":\\\"" << RIG_COMPILER_ID'
    text = replace(text, old, '''      << "\\\",\\\"bounded_reference_header_sha256\\\":\\\"" << BOUNDED_REFERENCE_SHA256
'''+old)
    path.chmod(0o644);path.write_text(text)
    cmake = source/'CMakeLists.txt';text=cmake.read_text()
    anchor = 'ament_target_dependencies(rig_plan_stream rclcpp dm_motor_interfaces can_bus)'
    text = replace(text, anchor, anchor+'''
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/bounded_unloaded_reference.hpp" BOUNDED_REFERENCE_SHA256)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS bounded_unloaded_reference.hpp)
target_compile_definitions(rig_plan_stream PRIVATE BOUNDED_REFERENCE_GUARD_HEADER="static_loading_guard.hpp" BOUNDED_REFERENCE_SHA256="${BOUNDED_REFERENCE_SHA256}")''')
    text += '''
add_executable(test_bounded_unloaded_reference test_bounded_unloaded_reference.cpp)
target_compile_features(test_bounded_unloaded_reference PRIVATE cxx_std_17)
target_compile_options(test_bounded_unloaded_reference PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_compile_definitions(test_bounded_unloaded_reference PRIVATE BOUNDED_REFERENCE_GUARD_HEADER="static_loading_guard.hpp")
add_test(NAME bounded_unloaded_reference COMMAND test_bounded_unloaded_reference)
'''
    cmake.chmod(0o644);cmake.write_text(text)
    report=dict(builder=reference(Path(__file__)),original=reference(original/'source/plan_stream.cpp'),
                modified=[reference(path),reference(cmake)],
                helper=reference(source/'bounded_unloaded_reference.hpp'),hardware_admission=False)
    (output/'PREPARED.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('original',type=Path);parser.add_argument('output',type=Path)
    args=parser.parse_args();print(json.dumps(prepare(args.original,args.output)))
