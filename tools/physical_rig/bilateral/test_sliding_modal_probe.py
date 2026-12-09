"""Bounded sliding identification contract; no ROS, motor actions or external I/O."""
import json
from pathlib import Path
import subprocess
import sys

import pytest

from run_trial import geometry, directed_reference, pair_pulse_plan, valid_driver_envelope, check_pulse_dispatch
from startup_guard import native_deadline, native_ready
from long_wire_audit import command_codes

HERE = Path(__file__).resolve().parent


def plan(tmp_path, *extra, explicit_gains=True):
    gains = ['--driver-kp', '5', '--driver-kd', '1'] if explicit_gains else []
    return subprocess.run([
        sys.executable, '-S', str(HERE / 'run_trial.py'),
        '--stream-binary', str(tmp_path / 'not built'),
        '--output', str(tmp_path / 'new output'),
        '--condition', 'bilateral_no_friction', '--speed', '.3',
        '--protocol', 'sliding_modal_probe', *gains,
        '--pair-pulse-torque', '.15', *extra,
    ], text=True, capture_output=True, timeout=5)


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('torque', [0., .15, .3])
def test_finite_plan_pulse_baseline_and_both_declared_directions(tmp_path, direction, torque):
    result = plan(tmp_path, '--direction', str(direction), '--pair-pulse-torque', str(torque))
    assert result.returncode == 0, result.stderr
    data = json.loads(result.stdout)
    expected = [[1., .01, torque], [2.5, .01, -torque]] if torque else []
    assert data['research_pair_pulse_plan'] == expected
    assert data['plan']['direction'] == direction
    g = data['geometry']
    assert g['duration'] == 13.1 and g['release_time'] == 8.05
    assert g['plateau'] == 7.5 and g['ramp'] == .25
    assert g['distance'] == pytest.approx(2.2875)
    assert g['signed_distance'] == pytest.approx(direction*2.2875)
    assert g['relative_position_min'] == min(0, g['signed_distance'])
    assert g['relative_position_max'] == max(0, g['signed_distance'])
    assert g['sliding_observation'] == 5.54 and g['observation'] == 5.
    assert not (tmp_path / 'new output').exists()
    assert 'rclpy' not in result.stderr


@pytest.mark.parametrize('extra', [
    ['--pair-pulse-torque', '-.15'], ['--pair-pulse-torque', '.300001'],
    ['--pair-pulse-torque', 'nan'], ['--speed', '.600001'],
    ['--speed', '0'], ['--speed', 'nan'], ['--speed', '-.3'],
    ['--direction', '0'], ['--condition', 'passive'],
    ['--condition', 'unilateral_friction'], ['--driver-torque-amplitude', '.1'],
    ['--release-plateau', '7.5'], ['--driver-kp', '501'], ['--driver-kd', '-1'],
])
def test_invalid_inputs_rejected_before_ros(tmp_path, extra):
    result = plan(tmp_path, *extra)
    assert result.returncode == 2
    assert not (tmp_path / 'new output').exists()
    assert 'rclpy' not in result.stderr


def test_explicit_c_gains_are_required_and_speed_ceiling_is_inclusive(tmp_path):
    result = plan(tmp_path, explicit_gains=False)
    assert result.returncode == 2 and 'explicit driver-kp and driver-kd' in result.stderr
    result = plan(tmp_path, '--speed', '.6')
    assert result.returncode == 0, result.stderr
    g = json.loads(result.stdout)['geometry']
    assert g['distance'] == pytest.approx(4.575)
    assert g['duration'] == 13.1


@pytest.mark.parametrize('protocol', ['sweep', 'release', 'modal_probe', 'torque_probe', 'stiffness_probe'])
def test_direction_option_cannot_silently_change_existing_python_protocols(tmp_path, protocol):
    result = plan(tmp_path, '--protocol', protocol, '--direction', '1')
    assert result.returncode == 2 and 'direction option requires sliding_modal_probe' in result.stderr


def test_reverse_envelope_checks_both_ends_and_native_margin():
    assert valid_driver_envelope(11., 2.2875, -1)
    assert not valid_driver_envelope(11., 2.2875, 1)
    assert valid_driver_envelope(-11., 2.2875, 1)
    assert not valid_driver_envelope(-11., 2.2875, -1)
    for origin, distance, direction in [(12.4, 0, 1), (-12.4, 0, -1),
                                        (10, 2.4, 1), (-10, 2.4, -1),
                                        (float('nan'), 1, 1), (0, -1, 1), (0, 1, 0)]:
        assert not valid_driver_envelope(origin, distance, direction)


def test_fixed_pulse_windows_no_late_catchup_and_complete_post_pulse_cruise():
    assert pair_pulse_plan('sliding_modal_probe', 0) == []
    pulses = pair_pulse_plan('sliding_modal_probe', .3)
    assert pulses == [(1., .01, .3), (2.5, .01, -.3)]
    g = geometry(.3, 'sliding_modal_probe')
    assert g['release_time'] - sum(pulses[-1][:2]) >= 5
    for onset, duration, torque in pulses:
        assert g['ramp']+.3 < onset < onset+duration < g['release_time']
        check_pulse_dispatch(onset, onset)
        check_pulse_dispatch(onset, onset+.019)
        for elapsed, pending, active in [(onset+.02001, False, False),
                                         (onset, True, False), (onset, False, True),
                                         (onset-.0001, False, False), (float('nan'), False, False)]:
            with pytest.raises(RuntimeError, match='no late catch-up'):
                check_pulse_dispatch(onset, elapsed, pending, active)


def test_sliding_startup_has_bounded_discovery_gate():
    assert native_deadline('sliding_modal_probe', 10) == 20
    assert not native_ready('sliding_modal_probe', 10, 17.99)
    assert native_ready('sliding_modal_probe', 10, 18)
    with pytest.raises(TimeoutError):
        native_ready('sliding_modal_probe', 10, 20)


@pytest.fixture(scope='module')
def sliding_native(tmp_path_factory):
    directory = tmp_path_factory.mktemp('sliding_native_math')
    source = (HERE / 'native_stream/stream.cpp').read_text()
    body = source[source.index('struct Reference'):source.index('int main')]
    path = directory / 'sliding.cpp'
    path.write_text('#include <cmath>\n#include <algorithm>\n#include <string>\n'
                    '#include <array>\n#include <vector>\n#include <iostream>\n'
                    '#include <iomanip>\n' + body + r'''
int main(){
 for(int direction : {-1,1})for(double origin : {-3.,3.})for(double speed : {.1,.3,.6}){
  const auto emit=[&](double t){
   const auto x=driver_target(t,origin,speed,"sliding_modal_probe",direction,5.,1.);
   std::cout<<std::setprecision(17)<<t<<' '<<origin<<' '<<speed<<' '<<direction<<' '
            <<x.reference.q<<' '<<x.reference.v<<' '<<x.kp<<' '<<x.kd<<' '
            <<x.torque<<' '<<x.reference.phase<<'\n';
  };
  for(int n=0;n<=6550;++n)emit(n*.002);
  for(double t:{.3,.55,8.05-1e-9,8.05,8.05+1e-9,13.10})emit(t);
 }
}
''')
    binary = directory / 'sliding'
    subprocess.run(['c++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                    str(path), '-o', str(binary)], check=True)
    return binary


def test_full_native_python_parity_and_exact_neutral_boundary(sliding_native):
    rows = subprocess.check_output([str(sliding_native)], text=True).splitlines()
    assert len(rows) == 12 * 6557
    for row in rows:
        time, origin, speed, direction, q, v, kp, kd, torque, phase = row.split()
        t, origin, speed = map(float, (time, origin, speed))
        direction = int(direction)
        q, v, kp, kd, torque = map(float, (q, v, kp, kd, torque))
        expected = directed_reference(t, origin, speed, 'sliding_modal_probe', direction)
        assert (q, v) == pytest.approx(expected[:2], abs=1e-12)
        assert phase == expected[2]
        if t >= 8.05:
            assert (q, v, kp, kd, torque) == (0., 0., 0., 0., 0.)
            assert command_codes(dict(q=q, v=v, kp=kp, kd=kd, torque=torque)) == (32767, 2047, 0, 0, 2047)
        else:
            assert (kp, kd, torque) == (5., 1., 0.)
            if .55 <= t < 8.05:
                assert v == direction*speed
                assert q == pytest.approx(origin+direction*(speed*.125+speed*(t-.55)), abs=1e-12)
