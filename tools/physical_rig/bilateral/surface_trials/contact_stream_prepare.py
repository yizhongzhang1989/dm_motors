"""Create a separate event-release producer from the frozen four-reader source.

This only prepares files; it neither builds nor starts a ROS participant.
"""
import hashlib
import shutil
from pathlib import Path


def install(parent, destination):
    parent, destination = Path(parent), Path(destination)
    manifest = parent / 'SOURCE-SHA256.txt'
    for line in manifest.read_text().splitlines():
        digest, relative = line.split('  ', 1)
        assert hashlib.sha256((parent / relative).read_bytes()).hexdigest() == digest
    shutil.copytree(parent, destination)
    here = Path(__file__).resolve().parent
    for name in ('contact_stream_gate.hpp', 'test_contact_stream_gate.cpp'):
        shutil.copyfile(here / name, destination / name)
    stream = destination / 'plan_stream.cpp'
    source = stream.read_text()

    def replace(old, new):
        nonlocal source
        assert source.count(old) == 1, old
        source = source.replace(old, new)

    replace('#include "plan.hpp"', '#include "plan.hpp"\n#include "contact_stream_gate.hpp"')
    replace('size_t required_target_readers{3};', 'size_t required_target_readers{4};')
    replace('if (value != "3" && value != "4") throw std::runtime_error("--required-target-readers must be 3 or 4");',
            'if (value != "4") throw std::runtime_error("Contact release requires exactly four target readers");')
    replace('  double arm_start = 0, start = 0, end = 0;',
            '  double arm_start = 0, start = 0, end = 0;\n  double release_trigger = 0, release_received = 0;')
    replace('rig_plan::InputGate gate;', 'contact_stream::Gate gate;')
    replace('rig_plan::InputEvent event;', 'contact_stream::Event event;')
    replace('gate.feed(std::string(buffer, static_cast<size_t>(count)), ready)',
            'gate.feed(std::string(buffer, static_cast<size_t>(count)), ready, mono())')
    source = source.replace('rig_plan::InputKind::', 'contact_stream::Kind::')
    replace('        start = mono();', '        start = mono();\n        gate.bind_start(start);')
    replace('      const double now = mono();', '''      if (event.kind == contact_stream::Kind::Release) {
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
      }''')
    replace('''          success = true;
          finished = true;
          reason = "completed";''', '''          reason = "moving_release_witness_timeout";
          break;''')
    token = '    << ",\\\"armed\\\":" << arm_start'
    # Add explicit variable-end metadata; no legacy fixed26 completion claim.
    replace(token, '''    << ",\\\"release_trigger\\\":" << release_trigger
    << ",\\\"release_received\\\":" << release_received
    << ",\\\"release_protocol\\\":\\\"contact_moving_unload_v1\\\""
    << ",\\\"release_gate_sha256\\\":\\\"" << CONTACT_GATE_SHA256 << "\\\""
''' + token)
    replace('    return run(config, plan);', '''    if (plan.duration != 26. || plan.axes.size() != 1 || plan.axes.begin()->first != 3)
      throw std::runtime_error("Contact release requires a C-only26s maximum plan");
    return run(config, plan);''')
    replace('      "ABORT\\\\n, EOF or handshake timeout terminates with failure.\\n"',
            '      "After GO+8 and before GO+25.9 send RELEASE <monotonic-trigger>\\\\n; maximum input age4ms.\\n"\n'
            '      "Missing witness by GO+25.9, ABORT\\\\n, EOF or handshake timeout fails and neutralizes.\\n"')
    stream.chmod(0o644)
    stream.write_text(source)
    cmake = destination / 'CMakeLists.txt'
    text = cmake.read_text() + '''
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/contact_stream_gate.hpp" CONTACT_GATE_SHA256)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS contact_stream_gate.hpp)
target_compile_definitions(rig_plan_stream PRIVATE CONTACT_GATE_SHA256="${CONTACT_GATE_SHA256}")
add_executable(contact_stream_gate_test test_contact_stream_gate.cpp)
target_compile_features(contact_stream_gate_test PRIVATE cxx_std_17)
target_compile_options(contact_stream_gate_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME contact_stream_gate_test COMMAND contact_stream_gate_test)
'''
    cmake.chmod(0o644)
    cmake.write_text(text)
    # The copied parent manifest is retained under a different name; it is not
    # represented as a manifest for the modified producer.
    (destination / 'SOURCE-SHA256.txt').rename(destination / 'PARENT-SOURCE-SHA256.txt')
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
