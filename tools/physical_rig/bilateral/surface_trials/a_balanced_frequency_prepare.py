"""Isolate the finite A producer for the native211 balanced diagnostic.

No live deployment or ROS operation. The original source and stop gate remain
available. A separate supervisor/private-transport qualification is required.
"""
import csv
import hashlib
from pathlib import Path
import shutil

from ac_balanced_frequency_profile import validate_plan


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def install(parent, model, destination):
    parent, model, destination = map(Path, (parent, model, destination))
    for line in (parent/'SOURCE-SHA256.txt').read_text().splitlines():
        digest, name = line.split('  ', 1)
        assert sha(parent/name) == digest
    with (model/'A-plan.csv').open() as stream:
        validate_plan(list(csv.DictReader(stream)), 1)
    shutil.copytree(parent, destination, ignore=shutil.ignore_patterns('__pycache__'))
    (destination/'SOURCE-SHA256.txt').unlink()
    shutil.copyfile(model/'A-plan.csv', destination/'A-plan.csv')
    shutil.copyfile(model/'source/balanced67_wave.hpp', destination/'balanced67_wave.hpp')
    header = destination/'a_damping_profile.hpp'
    header.write_text('''#pragma once
#include "plan.hpp"
#include "a_damping_stream_gate.hpp"
#include "balanced67_wave.hpp"

namespace a_damping_stream {
inline void validate_plan(const rig_plan::Plan &plan) {
  if (plan.duration != duration || plan.axes.size() != 1 || plan.axes.begin()->first != 1)
    throw std::invalid_argument("Only the fixed balanced A diagnostic is allowed");
  const auto &knots = plan.axes.at(1);
  if (knots.size() != 15751)
    throw std::invalid_argument("Complete 500Hz finite A plan required");
  for (size_t i=0; i<knots.size(); ++i) {
    const auto &k = knots[i];
    const auto &t = k.target;
    const auto delta = single_c_probe::balanced_a_delta(i);
    if (k.time != double(i)/500. || t.position != 0 || t.velocity != 0 || t.kp != 0 ||
        t.kd != (409.+.5)*5./4095. || t.torque != (2049.+delta+.5)*20./4095.-10.)
      throw std::invalid_argument("A target differs from selected balanced preload");
  }
}
}  // namespace a_damping_stream
''')
    parser = destination/'plan.hpp'
    text = parser.read_text()
    old = '''knot.target.kd == (819. + .5) * 5. / 4095. &&
        knot.target.torque == (2050. + .5) * 20. / 4095. - 10.;'''
    new = '''knot.target.kd == (409. + .5) * 5. / 4095. &&
        knot.target.torque == (2049. + .5) * 20. / 4095. - 10.;'''
    assert text.count(old) == 1
    parser.write_text(text.replace(old, new))
    stream = destination/'plan_stream.cpp'
    text = stream.read_text()
    assert text.count('A_constantD1_until_disabled_v1') == 1
    text = text.replace('A_constantD1_until_disabled_v1', 'A_balanced60_D409_until_disabled_v1')
    text = text.replace('A-only constant D819/FF2050 source; exactly two fixed31.5s plan rows.',
                        'A-only balanced diagnostic D409/FF2049+preload; fixed15751-knot31.5s plan.')
    stream.write_text(text)
    shutil.copyfile(Path(__file__).with_name('test_a_balanced_frequency_profile.cpp'),
                    destination/'test_a_damping_profile.cpp')
    cmake = destination/'CMakeLists.txt'
    text = cmake.read_text()
    old = 'plan_stream.cpp plan.hpp CMakeLists.txt a_damping_stream_gate.hpp a_damping_profile.hpp)'
    assert text.count(old) == 1
    cmake.write_text(text.replace(old, old[:-1]+' balanced67_wave.hpp)'))
    assert sha(parent/'a_damping_stream_gate.hpp') == sha(destination/'a_damping_stream_gate.hpp')
    assert sha(parent/'test_a_damping_stream_gate.cpp') == sha(destination/'test_a_damping_stream_gate.cpp')
    assert sha(model/'A-plan.csv') == sha(destination/'A-plan.csv')
    files = sorted(p for p in destination.rglob('*') if p.is_file())
    with (destination/'SOURCE-SHA256.txt').open('x') as out:
        for path in files:
            out.write(sha(path)+'  '+str(path.relative_to(destination))+'\n')
