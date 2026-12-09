"""Pure trajectory math parity, without ROS, a sender process or hardware."""
import importlib.util
import subprocess
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('release_reference_trial', HERE / 'run_trial.py')
trial = importlib.util.module_from_spec(spec)
spec.loader.exec_module(trial)


@pytest.fixture(scope='module')
def native_math(tmp_path_factory):
    directory = tmp_path_factory.mktemp('release_native_math')
    source = (HERE / 'native_stream/stream.cpp').read_text()
    body = source[source.index('struct Reference'):source.index('int main')]
    path = directory / 'math.cpp'
    path.write_text('#include <cmath>\n#include <algorithm>\n#include <string>\n#include <array>\n#include <vector>\n'
                    '#include <iostream>\n#include <iomanip>\n' + body +
                    '\nint main(int argc,char**argv){auto r=reference('
                    'std::stod(argv[1]),std::stod(argv[2]),std::stod(argv[3]),argv[4],argc>5?std::stod(argv[5]):.6);'
                    'std::cout<<std::setprecision(17)<<r.q<<" "<<r.v<<" "<<r.phase;}\n')
    binary = directory / 'math'
    subprocess.run(['c++', '-std=c++17', '-O2', str(path), '-o', str(binary)], check=True)
    return binary


@pytest.mark.parametrize('protocol', ['sweep', 'release'])
def test_python_native_reference_parity_and_release_boundary(native_math, protocol):
    for speed in [.6, 3., 9., 13.2]:
        geometry = trial.geometry(speed, protocol)
        ramp = max(.25, speed / 15.)
        assert geometry['ramp'] == ramp
        points = [0., .3, .3 + ramp / 2, .3 + ramp,
                  geometry['duration'] - .001, geometry['duration']]
        if protocol == 'release':
            release = .3 + ramp + .6
            assert geometry['release_time'] == release
            assert geometry['distance'] == pytest.approx(speed * (ramp / 2 + .6))
            points += [release - 1e-6, release, release + 5.]
        for time in points:
            q, v, phase = trial.reference(time, -10.5, speed, protocol)
            actual = subprocess.check_output(
                [str(native_math), str(time), '-10.5', str(speed), protocol], text=True).split()
            assert q == pytest.approx(float(actual[0]), abs=1e-12)
            assert v == pytest.approx(float(actual[1]), abs=1e-12)
            # Sweep's Python plan labels whole legs; the sender labels ramp/
            # steady/brake within each leg. Its numeric reference is identical.
            if protocol == 'release':
                assert phase == actual[2]
            if protocol == 'release' and time >= geometry['release_time']:
                assert (q, v, phase) == (0., 0., 'release_neutral')


@pytest.mark.parametrize('plateau', [2., 5.])
def test_extended_preparation_preserves_ramp_and_complete_neutral_observation(native_math, plateau):
    speed = .3
    geometry = trial.geometry(speed, 'release', plateau)
    release = .3 + .25 + plateau
    assert geometry['protocol_version'] == 3
    assert geometry['duration'] == pytest.approx(release + 5.05)
    assert geometry['windows'][0] == pytest.approx([release - .15, release - .03])
    for t in [.1, .425, .55, 1.15, release - 1e-6, release, release + 5.]:
        expected = trial.reference(t, -9., speed, 'release', plateau)
        actual = subprocess.check_output(
            [str(native_math), str(t), '-9', str(speed), 'release', str(plateau)], text=True).split()
        assert expected[:2] == pytest.approx(tuple(map(float, actual[:2])), abs=1e-12)
        assert expected[2] == actual[2]
        if t < 1.15:
            assert expected == trial.reference(t, -9., speed, 'release')


@pytest.mark.parametrize('plateau', [.59, 5.01, float('nan'), float('inf')])
def test_invalid_preparation_rejected_before_hardware(plateau):
    with pytest.raises(ValueError, match='release-plateau'):
        trial.geometry(.3, 'release', plateau)


def test_preparation_does_not_change_other_protocols():
    with pytest.raises(ValueError, match='requires release'):
        trial.geometry(.3, 'sweep', 2.)


def test_spring_response_readback_cannot_silently_change_the_acquisition():
    trial.verify_spring_response({}, 1., .04)  # Legacy unshaped controller.
    trial.verify_spring_response({'spring_high_frequency_ratio': .375,
                                 'spring_transition_time': .04}, .375, .04)
    for config in [{}, {'spring_high_frequency_ratio': .375},
                   {'spring_high_frequency_ratio': 1., 'spring_transition_time': .04},
                   {'spring_high_frequency_ratio': .375, 'spring_transition_time': .02}]:
        with pytest.raises(RuntimeError):
            trial.verify_spring_response(config, .375, .04)
    with pytest.raises(RuntimeError):
        trial.verify_spring_response({'spring_high_frequency_ratio': .375,
                                      'spring_transition_time': .04}, 1., .04)
    for ratio, tau in [(0, .04), (1.01, .04), (.375, 0), (.375, float('nan'))]:
        with pytest.raises(ValueError):
            trial.verify_spring_response({}, ratio, tau)


def test_finite_stiffness_probe_has_matching_small_return_trajectory(native_math):
    g=trial.geometry(.1,'stiffness_probe')
    assert g['duration']==1. and g['distance']==pytest.approx(.02)
    assert g['windows']==[]  # Screening cannot masquerade as formal speed validation.
    for t in [0,.1,.15,.2,.3,.4,.45,.5,.55,.6,.7,.8,.99,1.]:
        q,v,phase=trial.reference(t,11.,.1,'stiffness_probe')
        actual=subprocess.check_output([str(native_math),str(t),'11','.1','stiffness_probe'],text=True).split()
        assert (q,v)==pytest.approx(tuple(map(float,actual[:2])),abs=1e-12)
        assert phase==actual[2]
        assert 11.-1e-12<=q<=11.02+1e-12
    with pytest.raises(ValueError):trial.geometry(.31,'stiffness_probe')


def test_force_input_is_finite_smooth_opposite_and_has_five_second_release(native_math,tmp_path):
    import math
    g=trial.geometry(.3,'torque_probe')
    assert g['duration']-g['last_pulse_end']==pytest.approx(5.05)
    source=(HERE/'native_stream/stream.cpp').read_text();body=source[source.index('double torque_probe'):source.index('Reference reference')]
    path=tmp_path/'torque.cpp';path.write_text('#include <cmath>\n#include <array>\n#include <utility>\n#include <iostream>\n#include <iomanip>\n#include <string>\n'+body+'\nint main(int argc,char**argv){std::cout<<std::setprecision(17)<<torque_probe(std::stod(argv[1]),std::stod(argv[2]));}')
    binary=tmp_path/'torque';subprocess.run(['c++','-std=c++17','-O2',str(path),'-o',str(binary)],check=True)
    for t in [0,.5,.50001,.6,.7,.8,.89999,.9,1.5,2.,2.1,2.2,2.3,2.4,7.45]:
        expected=trial.torque_probe(t,1.2)
        assert expected==pytest.approx(float(subprocess.check_output([str(binary),str(t),'1.2'],text=True)),abs=1e-12)
        assert abs(expected)<=1.2
        assert trial.reference(t,200.,.3,'torque_probe')==(0.,0.,'torque_probe')
    for bad in [0,-.1,1.21,float('nan'),float('inf')]:
        with pytest.raises(ValueError):trial.torque_probe(.7,bad)
