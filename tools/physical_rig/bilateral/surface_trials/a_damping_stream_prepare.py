"""Prepare an isolated A-only damping producer; no ROS or hardware operations.

The C-only producer remains byte-identical. Normal A termination follows an
already observed A DISABLE; the supervisor, never this stdin parser, proves it.
"""
import hashlib
from pathlib import Path
import shutil


def install(parent, destination):
    parent, destination = Path(parent), Path(destination)
    for line in (parent / 'SOURCE-SHA256.txt').read_text().splitlines():
        digest, name = line.split('  ', 1)
        assert hashlib.sha256((parent / name).read_bytes()).hexdigest() == digest
    destination.mkdir()
    for name in ('plan_stream.cpp', 'plan.hpp', 'build_info.hpp.in'):
        shutil.copyfile(parent / name, destination / name)
    here = Path(__file__).resolve().parent
    for name in ('a_damping_stream_gate.hpp', 'a_damping_profile.hpp',
                 'test_a_damping_stream_gate.cpp', 'test_a_damping_profile.cpp'):
        shutil.copyfile(here / name, destination / name)
    stream = destination / 'plan_stream.cpp'
    source = stream.read_text()

    def replace(old, new):
        nonlocal source
        assert source.count(old) == 1, old
        source = source.replace(old, new)

    replace('#include "unloaded_stream_gate.hpp"', '#include "a_damping_profile.hpp"')
    source = source.replace('unloaded_stream::', 'a_damping_stream::')
    replace('Fixed26 release requires exactly four target readers', 'A damping requires exactly four target readers')
    replace('bool armed = false, started = false, finished = false, success = false;',
            'bool armed = false, started = false, finished = false, success = false, off_notice = false;')
    replace('before >= start + 26.', 'before >= start + a_damping_stream::duration')
    replace('target_publish_crossed_fixed_endpoint', 'target_publish_crossed_A_deadline')
    replace('''      if (event.kind == a_damping_stream::Kind::Probe || event.kind == a_damping_stream::Kind::Check) {''', '''      if (event.kind == a_damping_stream::Kind::Release) {
        release_trigger = event.trigger_time;
        release_received = mono();
        off_notice = success = finished = true;
        reason = event.reason;
        break;  // A is reported already disabled. No normal NEUTRAL is sent.
      }
      if (event.kind == a_damping_stream::Kind::Probe || event.kind == a_damping_stream::Kind::Check) {''')
    replace('''      if (endpoint.kind == a_damping_stream::Kind::Release) {
        release_trigger = endpoint.trigger_time;
        release_received = now;
        success = finished = true;
        reason = endpoint.reason;
        break;  // Source NEUTRAL is next; no endpoint trajectory target.
      }
''', '')
    replace('fixed_endpoint_not_dispatched', 'A_off_notice_missing')
    replace('''  if (success && end > release_trigger + .004) {
    success = false;
    reason = "fixed_endpoint_dispatch_late";
  }''', '''  if (success && end > release_trigger + a_damping_stream::off_notice_age) {
    success = false;
    reason = "A_off_notice_processing_late";
  }''')
    replace('''  // Withdraw only this stream's source on every termination path, even before
  // GO. A zero target here could replace a newer owner's effort; source-scoped
  // NEUTRAL is a no-op for unrelated active sources. Never enable/disable.
  for (const auto &[id, axis] : axes) {''', '''  // Abnormal termination withdraws this source. A valid normal notice reports
  // hardware already disabled, so it must not insert a pre-FD neutral stage.
  // The parent and independent monitor must prove that hardware assertion.
  if (!off_notice) for (const auto &[id, axis] : axes) {''')
    replace('''  for (auto &[id, axis] : axes) {
    try {
      axis.neutral_dds_acked''', '''  if (!off_notice) for (auto &[id, axis] : axes) {
    try {
      axis.neutral_dds_acked''')
    replace('''  if (!neutral_errors.empty()) reason += "; neutral_publish_or_log_failed";''', '''  bool final_targets_dds_acked = false;
  if (off_notice) {
    auto &axis = axes.at(1);
    final_targets_dds_acked = axis.publisher->get_subscription_count() >= 4 &&
      axis.publisher->wait_for_all_acked(std::chrono::milliseconds(200));
    if (!final_targets_dds_acked) {success = false; reason += "; final_target_ack_failed";}
  }
  if (!neutral_errors.empty()) reason += "; neutral_publish_or_log_failed";''')
    replace('unloaded_fixed26_v1', 'A_constantD1_until_disabled_v1')
    replace('UNLOADED_GATE_SHA256', 'A_DAMPING_GATE_SHA256')
    replace('''    << ",\\\"release_received\\\":" << release_received''', '''    << ",\\\"release_received\\\":" << release_received
    << ",\\\"off_notice_received\\\":" << (off_notice ? "true" : "false")
    << ",\\\"final_targets_dds_acked\\\":" << (final_targets_dds_acked ? "true" : "false")
    << ",\\\"profile_sha256\\\":\\\"" << A_DAMPING_PROFILE_SHA256 << "\\\""''')
    replace('''    if (plan.duration != 26. || plan.axes.size() != 1 || plan.axes.begin()->first != 3)
      throw std::runtime_error("Fixed26 release requires a C-only26s plan");''',
            '    a_damping_stream::validate_plan(plan);')
    # Replace outdated generic help rather than leaving contradictory ARM/stop claims.
    begin = source.index('    std::cout << "Usage: rig_plan_stream')
    end = source.index('    return 0;', begin)
    source = source[:begin] + '''    std::cout << "A-only constant D819/FF2050 source; exactly two fixed31.5s plan rows.\\n"
      "Use --plan --client --commands --summary, four target readers.\\n"
      "PROBE, CHECK, ARM, GO are required in order. Parent owns ENABLE and delivery proof.\\n"
      "A_OFF <observed-off-steady-time> after GO+31 and before GO+31.5 completes without NEUTRAL.\\n"
      "Notice age <=20ms. Supervisors independently prove A disabled after C-off+5s.\\n"
      "Missing notice, ABORT, EOF, signal or malformed input fails and source-neutralizes A.\\n"
      "This process never sends ENABLE/DISABLE or touches B/C.\\n";
''' + source[end:]
    stream.write_text(source)

    parser = destination / 'plan.hpp'
    text = parser.read_text()
    old = 'if (knots.empty() && (knot.target.velocity != 0 || knot.target.torque != 0)) {'
    assert text.count(old) == 1
    text = text.replace(old, '''const bool exact_a_damping_arm = cells[1] == "1" && knot.target.position == 0 &&
        knot.target.velocity == 0 && knot.target.kp == 0 &&
        knot.target.kd == (819. + .5) * 5. / 4095. &&
        knot.target.torque == (2050. + .5) * 20. / 4095. - 10.;
      if (knots.empty() && (knot.target.velocity != 0 || knot.target.torque != 0) && !exact_a_damping_arm) {''')
    parser.write_text(text)
    (destination / 'CMakeLists.txt').write_text('''cmake_minimum_required(VERSION 3.16)
project(rig_a_damping_stream LANGUAGES CXX)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(dm_motor_interfaces REQUIRED)
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/plan_stream.cpp" RIG_SOURCE_SHA256)
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/plan.hpp" RIG_PLAN_HEADER_SHA256)
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/CMakeLists.txt" RIG_CMAKE_SHA256)
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/a_damping_stream_gate.hpp" A_DAMPING_GATE_SHA256)
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/a_damping_profile.hpp" A_DAMPING_PROFILE_SHA256)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS plan_stream.cpp plan.hpp CMakeLists.txt a_damping_stream_gate.hpp a_damping_profile.hpp)
configure_file(build_info.hpp.in "${CMAKE_CURRENT_BINARY_DIR}/generated/plan_build_info.hpp" @ONLY)
add_executable(rig_plan_stream plan_stream.cpp)
target_include_directories(rig_plan_stream PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_compile_features(rig_plan_stream PRIVATE cxx_std_17)
target_compile_options(rig_plan_stream PRIVATE -Wall -Wextra -Werror)
target_compile_definitions(rig_plan_stream PRIVATE RIG_PLAN_HEADER_SHA256="${RIG_PLAN_HEADER_SHA256}" A_DAMPING_GATE_SHA256="${A_DAMPING_GATE_SHA256}" A_DAMPING_PROFILE_SHA256="${A_DAMPING_PROFILE_SHA256}")
ament_target_dependencies(rig_plan_stream rclcpp dm_motor_interfaces)
include(CTest)
add_executable(a_gate_test test_a_damping_stream_gate.cpp)
target_compile_features(a_gate_test PRIVATE cxx_std_17)
target_compile_options(a_gate_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME a_gate COMMAND a_gate_test)
add_executable(a_profile_test test_a_damping_profile.cpp)
target_compile_features(a_profile_test PRIVATE cxx_std_17)
target_compile_options(a_profile_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME a_profile COMMAND a_profile_test "${CMAKE_CURRENT_SOURCE_DIR}/A-plan.csv")
''')
    with (destination / 'A-plan.csv').open('x') as out:
        out.write('time,axis,position,velocity,kp,kd,torque\n')
        for time in (0, 31.5):
            out.write(f'{time},1,0,0,0,{819.5*5/4095!r},{2050.5*20/4095-10!r}\n')
    files = sorted(p for p in destination.rglob('*') if p.is_file())
    with (destination / 'SOURCE-SHA256.txt').open('x') as out:
        for path in files:
            out.write(hashlib.sha256(path.read_bytes()).hexdigest()+'  '+str(path.relative_to(destination))+'\n')
