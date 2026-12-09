"""Finite modal identification contract; pure Python/C++, no ROS or hardware."""
import json
from pathlib import Path
import subprocess
import sys

import pytest

from run_trial import geometry, reference, pair_pulse_plan
from startup_guard import native_deadline, native_ready
from long_wire_audit import command_codes

HERE = Path(__file__).resolve().parent


def plan(tmp_path, *extra):
    return subprocess.run([
        sys.executable, '-S', str(HERE / 'run_trial.py'),
        '--stream-binary', str(tmp_path / 'not built'),
        '--output', str(tmp_path / 'new output'),
        '--condition', 'bilateral_no_friction', '--speed', '.3',
        '--protocol', 'modal_probe', '--driver-kp', '0', '--driver-kd', '0',
        '--pair-pulse-torque', '.15', *extra,
    ], text=True, capture_output=True, timeout=5)


def test_finite_modal_plan_and_no_ros_or_output_side_effects(tmp_path):
    result = plan(tmp_path)
    assert result.returncode == 0, result.stderr
    data = json.loads(result.stdout)
    assert data['research_pair_pulse_plan'] == [[.5, .01, .15], [2., .01, -.15]]
    assert data['geometry']['duration'] == 7.45
    assert data['geometry']['distance'] == 0
    assert data['geometry']['pulse_duration'] == .01
    assert data['geometry']['last_pulse_end'] == 2.01
    assert data['geometry']['neutral_observation'] == 5.44
    assert not (tmp_path / 'new output').exists()
    assert 'rclpy' not in result.stderr


@pytest.mark.parametrize('extra', [
    ['--pair-pulse-torque', '0'], ['--pair-pulse-torque', '-.15'],
    ['--pair-pulse-torque', '.300001'], ['--pair-pulse-torque', 'nan'],
    ['--pair-pulse-torque', 'inf'], ['--driver-kp', '.01'],
    ['--driver-kd', '.01'], ['--driver-torque-amplitude', '.1'],
    ['--condition', 'passive'], ['--condition', 'unilateral_friction'],
    ['--release-plateau', '1'], ['--speed', 'nan'],
])
def test_modal_invalid_boundaries_rejected_before_ros(tmp_path, extra):
    result = plan(tmp_path, *extra)
    assert result.returncode == 2
    assert 'rclpy' not in result.stderr
    assert not (tmp_path / 'new output').exists()


def test_maximum_b_pulse_and_fixed_duration(tmp_path):
    data = json.loads(plan(tmp_path, '--pair-pulse-torque', '.3').stdout)
    assert data['research_pair_pulse_plan'] == [[.5, .01, .3], [2., .01, -.3]]
    # Half-open pulse intervals, well-separated observations, and a full tail.
    pulses = pair_pulse_plan('modal_probe', .3)
    for onset, duration, torque in pulses:
        assert duration == .01 and abs(torque) <= .3
        def value(t):
            return sum(a for o, d, a in pulses if o <= t < o+d)
        assert value(onset-1e-9) == 0
        assert value(onset) == torque
        assert value(onset+duration-1e-9) == torque
        assert value(onset+duration) == 0
    assert geometry(.3, 'modal_probe')['duration'] - sum(pulses[-1][:2]) >= 5


def test_existing_pulse_defaults_and_signed_research_options_unchanged():
    for protocol in ('sweep', 'release', 'stiffness_probe', 'torque_probe', 'long_variable'):
        assert pair_pulse_plan(protocol, 0) == []
    assert pair_pulse_plan('sweep', -.3) == [(.5, .15, -.3), (1.5, .15, .3)]
    assert pair_pulse_plan('stiffness_probe', .15) == [(.2, .1, .15), (.6, .1, -.15)]
    assert geometry(.3)['duration'] == pytest.approx(3.25)
    assert geometry(.3, 'torque_probe')['last_pulse_end'] == 2.4


def test_modal_startup_uses_unchanged_short_discovery_deadline():
    assert native_deadline('modal_probe', 100.) == 110.
    assert not native_ready('modal_probe', 100., 107.999)
    assert native_ready('modal_probe', 100., 108.)
    with pytest.raises(TimeoutError):
        native_ready('modal_probe', 100., 110.)


@pytest.fixture(scope='module')
def modal_native(tmp_path_factory):
    directory = tmp_path_factory.mktemp('modal_native_math')
    source = (HERE / 'native_stream/stream.cpp').read_text()
    body = source[source.index('struct Reference'):source.index('int main')]
    path = directory / 'modal.cpp'
    # This calls exactly the helper used to populate the production native
    # MotorSetpoint, including P/D/FF, across every 500 Hz sample and boundaries.
    path.write_text('#include <cmath>\n#include <algorithm>\n#include <string>\n'
                    '#include <array>\n#include <vector>\n#include <iostream>\n'
                    '#include <iomanip>\n' + body + r'''
int main(){
 for(int direction : {-1,1})for(double origin : {-12.,0.,12.}){
  for(int n=0;n<=3725;++n){
   const double t=n*.002;
   const auto x=driver_target(t,origin,.3,"modal_probe",direction,15.,.7,.6,.3);
   std::cout<<std::setprecision(17)<<t<<' '<<origin<<' '<<direction<<' '
            <<x.reference.q<<' '<<x.reference.v<<' '<<x.kp<<' '<<x.kd<<' '
            <<x.torque<<' '<<x.reference.phase<<'\n';
  }
 }
}
''')
    binary = directory / 'modal'
    subprocess.run(['c++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                    str(path), '-o', str(binary)], check=True)
    return binary


def test_full_modal_native_python_reference_and_exact_neutral_wire_codes(modal_native):
    rows = subprocess.check_output([str(modal_native)], text=True).splitlines()
    assert len(rows) == 6 * 3726
    for row in rows:
        time, origin, direction, q, v, kp, kd, torque, phase = row.split()
        values = tuple(map(float, (q, v, kp, kd, torque)))
        assert values == (0., 0., 0., 0., 0.)
        assert reference(float(time), float(origin), .3, 'modal_probe') == (0., 0., phase)
        # MIT zero has midpoint truncation in q/v/torque; P and D codes are
        # truly zero. A decoded +/-half LSB is not a nonzero torque request.
        assert command_codes(dict(zip(('q', 'v', 'kp', 'kd', 'torque'), values))) == (32767, 2047, 0, 0, 2047)
