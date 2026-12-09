"""Derive an isolated fixed26 producer from the frozen contact producer.

Preparation only. No ROS participant or hardware operation is started here.
"""
import hashlib
import shutil
from pathlib import Path


def install(parent, destination):
    parent, destination = Path(parent), Path(destination)
    for line in (parent / 'SOURCE-SHA256.txt').read_text().splitlines():
        digest, relative = line.split('  ', 1)
        assert hashlib.sha256((parent / relative).read_bytes()).hexdigest() == digest
    shutil.copytree(parent, destination)
    here = Path(__file__).resolve().parent
    for name in ('unloaded_stream_gate.hpp', 'test_unloaded_stream_gate.cpp'):
        shutil.copyfile(here / name, destination / name)
    stream = destination / 'plan_stream.cpp'
    source = stream.read_text()

    def replace(old, new):
        nonlocal source
        assert source.count(old) == 1, old
        source = source.replace(old, new)

    replace('#include "contact_stream_gate.hpp"', '#include "unloaded_stream_gate.hpp"')
    source = source.replace('contact_stream::', 'unloaded_stream::')
    replace('''      if (event.kind == unloaded_stream::Kind::Release) {
        release_trigger = event.trigger_time;
        release_received = mono();
        success = release_received - release_trigger <= .004;
        finished = success;
        reason = success ? "moving_release" : "release_dispatch_late";
        break;  // No further trajectory target; source NEUTRAL below is next.
      }
      const double now = mono();
      if (started && now >= start + 25.9) {
        reason = "moving_release_witness_timeout";
        break;
      }''', '''      const double now = mono();
      const auto endpoint = gate.tick(now);
      if (endpoint.kind == unloaded_stream::Kind::Failure) {
        reason = endpoint.reason;
        break;
      }
      if (endpoint.kind == unloaded_stream::Kind::Release) {
        release_trigger = endpoint.trigger_time;
        release_received = now;
        success = finished = true;
        reason = endpoint.reason;
        break;  // Source NEUTRAL is next; no endpoint trajectory target.
      }''')
    replace('reason = "moving_release_witness_timeout";', 'reason = "fixed_endpoint_not_dispatched";')
    replace('''    const double before = mono();
    if (neutral)''', '''    const double before = mono();
    // Recheck immediately before the publish call, after message construction.
    // Crossing the endpoint here is a failed run, followed by source withdrawal.
    if (!neutral && started && before >= start + 26.)
      throw std::runtime_error("target_publish_crossed_fixed_endpoint");
    if (neutral)''')
    replace('  end = mono();', '''  end = mono();
  if (success && end > release_trigger + .004) {
    success = false;
    reason = "fixed_endpoint_dispatch_late";
  }''')
    replace('contact_moving_unload_v1', 'unloaded_fixed26_v1')
    replace('CONTACT_GATE_SHA256', 'UNLOADED_GATE_SHA256')
    replace('Contact release requires exactly four target readers', 'Fixed26 release requires exactly four target readers')
    replace('Contact release requires a C-only26s maximum plan', 'Fixed26 release requires a C-only26s plan')
    replace(r'''      "After GO+8 and before GO+25.9 send RELEASE <monotonic-trigger>\\n; maximum input age4ms.\n"
      "Missing witness by GO+25.9, ABORT\\n, EOF or handshake timeout fails and neutralizes.\n"''', r'''      "At GO+26 the stream automatically withdraws; dispatch later than4ms fails.\n"
      "External RELEASE is invalid. ABORT\\n, EOF, partial input at endpoint or handshake timeout fails and neutralizes.\n"''')
    replace('(default 3)', '(default 4)')
    stream.chmod(0o644)
    stream.write_text(source)
    cmake = destination / 'CMakeLists.txt'
    text = cmake.read_text() + '''
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/unloaded_stream_gate.hpp" UNLOADED_GATE_SHA256)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS unloaded_stream_gate.hpp)
target_compile_definitions(rig_plan_stream PRIVATE UNLOADED_GATE_SHA256="${UNLOADED_GATE_SHA256}")
add_executable(unloaded_stream_gate_test test_unloaded_stream_gate.cpp)
target_compile_features(unloaded_stream_gate_test PRIVATE cxx_std_17)
target_compile_options(unloaded_stream_gate_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME unloaded_stream_gate_test COMMAND unloaded_stream_gate_test)
'''
    cmake.chmod(0o644)
    cmake.write_text(text)
    (destination / 'SOURCE-SHA256.txt').rename(destination / 'CONTACT-PARENT-SOURCE-SHA256.txt')
    files = sorted(p for p in destination.rglob('*') if p.is_file())
    with (destination / 'SOURCE-SHA256.txt').open('x') as output:
        for path in files:
            output.write(hashlib.sha256(path.read_bytes()).hexdigest() + '  ' + str(path.relative_to(destination)) + '\n')


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('parent', type=Path)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    install(args.parent, args.destination)
