import math
import subprocess

import pytest
import steady_release as wave


def test_full_cpp_python_wire_plan_and_finite_envelope(tmp_path):
    src, binary = tmp_path/'wave.cpp', tmp_path/'wave'
    src.write_text('#include <cmath>\n#include <iostream>\nconstexpr long anchor_code=46000;\n'
                   + wave.cpp_expected()
                   + '\nint main(){for(size_t i=0;i<13001;++i)std::cout<<position_code(i)<<"\\n";}')
    subprocess.run(['g++', '-std=c++17', '-O2', str(src), '-o', str(binary)], check=True)
    actual = list(map(int, subprocess.check_output([str(binary)]).split()))
    assert actual == [wave.code(46000, i) for i in range(13001)]
    assert min(actual) == 46000 and max(actual) == 46461 and actual[-1] == 46433
    assert max(abs(b-a) for a, b in zip(actual, actual[1:])) == 1
    for t in (1., 8., 10., 17., 19.):
        assert abs(wave.position_offset(t+1e-7)-wave.position_offset(t-1e-7)) < 5e-9
        left = (wave.position_offset(t)-wave.position_offset(t-1e-5))/1e-5
        right = (wave.position_offset(t+1e-5)-wave.position_offset(t))/1e-5
        assert abs(left-right) < 3e-7
    for begin, end, rate in wave.PLATEAUS:
        assert end-begin == 5
        assert math.isclose((wave.position_offset(end)-wave.position_offset(begin))/5,
                            rate, abs_tol=1e-14)
    assert math.isclose((wave.position_offset(26)-wave.position_offset(25.9))/.1,
                        .022, abs_tol=1e-14)


@pytest.mark.parametrize('bad', [-1, 26.001, float('nan'), float('inf')])
def test_reject_out_of_plan_time(bad):
    with pytest.raises(ValueError): wave.position_offset(bad)


@pytest.mark.parametrize('bad', [-1, 13001, .5])
def test_reject_out_of_plan_index(bad):
    with pytest.raises(ValueError): wave.code(46000, bad)
