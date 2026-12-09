"""Compile the selected producer's exact seven-second validator without ROS I/O."""
from pathlib import Path
import json
import hashlib
import subprocess


def file_ref(path):
    p = Path(path).resolve()
    return dict(path=str(p), sha256=hashlib.sha256(p.read_bytes()).hexdigest())


reference = file_ref


def build(bundle_ref, output):
    from unloaded_runtime_context import read, checked
    from prepare_unloaded_profile import put
    bundle = read(bundle_ref)
    source = checked(bundle['source_cpp']).decode()
    begin, end = source.index('void validate_pose_plan('), source.index('\nstruct Axis', source.index('void validate_pose_plan('))
    body = source[begin:end]
    output = Path(output); output.mkdir()
    cpp = output/'validate.cpp'
    cpp.write_text('#include "plan.hpp"\n#include "feedback_pose_preparation.hpp"\n#include <fstream>\n#include <iostream>\n'
        'namespace pose=surface_research::feedback_pose;\n'+body+'''
int main(int argc,char** argv) {
  try {
    if(argc!=2)throw std::runtime_error("One exact pose plan required");
    std::ifstream in(argv[1]);if(!in)throw std::runtime_error("Pose plan unavailable");
    validate_pose_plan(rig_plan::parse(in));
    std::cout << "{\\"passed\\":true,\\"rows\\":3501,\\"duration\\":7,\\"axis\\":3}\\n";
    return 0;
  } catch(const std::exception& e) {std::cerr<<e.what()<<'\\n';return 1;}
}
''')
    command = ['/usr/bin/g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
               '-DBOUNDED_REFERENCE_GUARD_HEADER="static_loading_guard.hpp"', '-I', str(Path(bundle['source_cpp']['path']).parent),
               str(cpp), '-o', str(output/'validate')]
    run = subprocess.run(command, capture_output=True, text=True, timeout=45)
    receipt = put(output/'RUN.json', dict(command=command, returncode=run.returncode, stdout=run.stdout, stderr=run.stderr))
    if run.returncode:
        raise ValueError('Exact producer validator compile failed: '+run.stderr)
    return put(output/'BUILD.json', dict(passed=True, parser=reference(output/'validate'), validator=reference(cpp),
        source_bundle=bundle_ref, original_function_byte_equal=True, run=receipt, checker=reference(__file__), hardware_admission=False))


def validate(plan_ref, parser_ref, output):
    from unloaded_runtime_context import read, checked
    from prepare_unloaded_profile import put
    p = read(parser_ref); bundle = read(p['source_bundle'])
    checked(plan_ref); checked(p['parser']); checked(p['validator'])
    for key in ('source_binary', 'source_cpp', 'plan_header', 'control_header', 'guard_header'):
        checked(bundle[key])
    run = subprocess.run([p['parser']['path'], plan_ref['path']], capture_output=True, text=True, timeout=10)
    if run.returncode or json.loads(run.stdout) != dict(passed=True, rows=3501, duration=7, axis=3):
        raise ValueError('Actual selected producer validator rejected pose plan: '+run.stderr)
    return put(output, dict(passed=True, rows=3501, duration=7, axis=3, hardware_admission=False, source_started=False,
        plan=plan_ref, **{k: bundle[k] for k in ('source_binary', 'source_cpp', 'plan_header')},
        validator=p['validator'], checker=reference(__file__), parser_build=parser_ref,
        command=[p['parser']['path'], plan_ref['path']], stdout=run.stdout))
