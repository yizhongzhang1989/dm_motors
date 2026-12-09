import math
import subprocess

import pytest
import steady_feedforward_v2 as wave


@pytest.mark.parametrize('peak', [0, 31, 61])
def test_complete_wire_plan_and_input_envelopes(tmp_path, peak):
    src, binary = tmp_path/'wave.cpp', tmp_path/'wave'
    src.write_text('#include <cmath>\n#include <iostream>\nconstexpr long anchor_code=46000;\n'
                   + wave.cpp_expected(peak)
                   + '\nint main(){for(size_t i=0;i<13001;++i)std::cout<<position_code(i)'
                     '<<" "<<loading_torque_code(i)<<" "'
                     '<<unsigned((loading_torque_request(i)+10.)*4095./20.)<<" "<<std::hexfloat<<loading_torque_request(i)<<"\\n";}')
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-O2',
                    str(src), '-o', str(binary)], check=True)
    lines = [row.split() for row in subprocess.check_output([str(binary)]).decode().splitlines()]
    actual = [list(map(int, row[:3])) for row in lines]
    assert [float.fromhex(row[3]) for row in lines] == [wave.torque_request(i, peak) for i in range(13001)]
    expected = [[wave.code(46000, i), wave.torque_code(i, peak),
                 int((wave.torque_request(i, peak)+10)*4095/20)] for i in range(13001)]
    assert actual == expected
    assert all(t == encoded for _, t, encoded in actual)
    position, torque = zip(*[(q, t) for q, t, _ in actual])
    assert min(position) == 46000 and max(position) == 46419 and position[-1] == 46393
    assert min(torque) == 2047-peak and max(torque) == 2047+peak
    assert torque[0] == 2047 and torque[-1] == 2047+peak
    assert max(abs(b-a) for a, b in zip(position, position[1:])) == 1
    assert max(abs(b-a) for a, b in zip(torque, torque[1:])) <= 1
    assert max(abs((t*20/4095)-10) for t in torque) < .301
    for t in (1., 8., 10., 17., 19.):
        left = (wave.position_offset(t)-wave.position_offset(t-1e-5))/1e-5
        right = (wave.position_offset(t+1e-5)-wave.position_offset(t))/1e-5
        assert abs(left-right) < 3e-7
        assert abs(wave.rate_fraction(t+1e-7)-wave.rate_fraction(t-1e-7)) < 3e-7
    for begin, end, rate in wave.PLATEAUS:
        assert end-begin == 5
        assert math.isclose((wave.position_offset(end)-wave.position_offset(begin))/5,
                            rate, abs_tol=1e-14)
    assert wave.rate_fraction(26) == 1


@pytest.mark.parametrize('bad', [-1, 26.001, float('nan'), float('inf')])
def test_invalid_time(bad):
    with pytest.raises(ValueError): wave.position_offset(bad)
    with pytest.raises(ValueError): wave.rate_fraction(bad)


@pytest.mark.parametrize('bad', [-1, 13001, .5, True])
def test_invalid_index(bad):
    with pytest.raises(ValueError): wave.code(46000, bad)
    with pytest.raises(ValueError): wave.torque_code(bad, 61)


@pytest.mark.parametrize('bad', [-1, 62, 31.0, True])
def test_unselected_feedforward(bad):
    with pytest.raises(ValueError): wave.torque_code(0, bad)
    with pytest.raises(ValueError): wave.cpp_expected(bad)
