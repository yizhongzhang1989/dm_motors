"""Check every independently compiled model target against the saved-plan generator."""
import shutil
import subprocess

import pytest
import rate_stroke as wave


def test_cpp_python_codec_agreement_and_motion_envelope(tmp_path):
    compiler = shutil.which('g++')
    if compiler is None:
        pytest.skip('g++ is needed for the independent C++ waveform check')
    source = tmp_path/'wave.cpp'
    binary = tmp_path/'wave'
    source.write_text('#include <cmath>\n#include <algorithm>\n#include <iostream>\n'
                      'constexpr long anchor_code=46000;\n'+wave.cpp_expected()+
                      '\nint main(){for(size_t i=0;i<13001;++i)std::cout<<position_code(i)<<"\\n";}')
    subprocess.run([compiler,'-std=c++17','-O2',str(source),'-o',str(binary)],check=True)
    actual = list(map(int,subprocess.check_output([str(binary)]).split()))
    assert actual == [wave.code(46000,i) for i in range(13001)]
    assert max(abs(value-46000) for value in actual) == 71
    assert actual[1750] == 46071 and actual[1250] == 45929
    assert all(value == 46000 for value in actual[:501]+actual[10500:])
    assert all(actual[i] == actual[i+1000] for i in range(1000,9001))
