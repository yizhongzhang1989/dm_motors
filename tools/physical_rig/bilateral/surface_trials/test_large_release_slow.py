import math
import shutil
import subprocess

import pytest
import large_release_slow as wave


def test_finite_release_waveform_and_independent_codec(tmp_path):
    compiler = shutil.which('g++')
    if compiler is None:
        pytest.skip('g++ required for independent model-code validation')
    src, binary = tmp_path/'wave.cpp',tmp_path/'wave'
    src.write_text('#include <cmath>\n#include <algorithm>\n#include <iostream>\n'
                   'constexpr long anchor_code=46000;\n'+wave.cpp_expected()+
                   '\nint main(){for(size_t i=0;i<13001;++i)std::cout<<position_code(i)<<"\\n";}')
    subprocess.run([compiler,'-std=c++17','-O2',str(src),'-o',str(binary)],check=True)
    actual = list(map(int,subprocess.check_output([str(binary)]).split()))
    assert actual == [wave.code(46000,i) for i in range(13001)]
    assert max(abs(value-46000) for value in actual) == 315
    assert all(value == 46000 for value in actual[:501])
    assert abs(wave.position_offset(26)+.12*math.sin(math.pi*.05)) < 1e-14
    # Verify a real nonzero slope at withdrawal, not the former static tail.
    slope = (wave.position_offset(26)-wave.position_offset(25.999))/.001
    assert -.075 < slope < -.074
    assert abs(actual[-1]-actual[-51]) >= 19
    with pytest.raises(ValueError):
        wave.code(46000,13001)
