"""Check real executable import paths in fresh processes, before any ROS setup.

Help and recorder self-test modes exit before configuration validation or ROS
initialization. Existing task environments supply profile data only; no task
execution, controller launch, enable, or monitor execution is requested.
"""
import argparse
import json
from pathlib import Path
import subprocess

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from unloaded_runtime_context import read


def check(runtime, active_environment, passive_environment, output):
    runtime, output = Path(runtime).resolve(), Path(output).resolve()
    output.mkdir()
    references = {'active': active_environment, 'passive': passive_environment}
    environments = {role: read(ref) for role, ref in references.items() if ref is not None}
    if not environments:
        raise ValueError('At least one actual role environment required')
    cases = [
        ('active_parent', 'active', 'active/supervisor/parent_runner.DRAFT.py', ['--help']),
        ('active_monitor', 'active', 'active/supervisor/monitor/stop_monitor.DRAFT.py', ['--help']),
        ('passive_parent', 'passive', 'passive/supervisor/passive_reference_parent.py', ['--help']),
        ('passive_monitor', 'passive', 'passive/supervisor/passive_reference_monitor.py', ['--help']),
        ('passive_recorder', 'passive', 'passive/supervisor/passive_reference_recorder.py', ['--help']),
    ]
    recorder = output/'recorder-selftest'
    recorder.mkdir()
    cases.append(('active_recorder', 'active', 'active/recorder/entry.py',
                  ['--output', str(recorder), '--entry-selftest']))
    results = []
    for name, role, relative, arguments in cases:
        if role not in environments:
            continue
        program = runtime/relative
        command = ['/usr/bin/python3', '-B', str(program), *arguments]
        run = subprocess.run(command, env=environments[role], cwd=output,
                             capture_output=True, text=True, timeout=15)
        expected = ('ENTRY_SELFTEST' in run.stdout if name == 'active_recorder'
                    else 'usage:' in run.stdout and '--help' in run.stdout)
        results.append(dict(name=name, program=reference(program), command=command,
                            returncode=run.returncode, stdout=run.stdout, stderr=run.stderr,
                            passed=run.returncode == 0 and expected))
    report = dict(passed=all(r['passed'] for r in results), cases=results,
                  runtime_build=reference(runtime/'BUILD.json'),
                  environments={k: v for k, v in references.items() if v is not None},
                  source=reference(__file__), fresh_interpreter_for_each=True,
                  caller_sys_path_not_inherited=True, no_ROS_initialization=True,
                  no_hardware_execution=True, hardware_admission=False,
                  scope='Real executable import/CLI coverage only; live configuration and full lifecycle still required')
    put(output/'RESULT.json', report)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime', required=True)
    parser.add_argument('--active-environment', required=True)
    parser.add_argument('--passive-environment', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    report = check(args.runtime, reference(args.active_environment),
                   reference(args.passive_environment), args.output)
    print(json.dumps(dict(passed=report['passed'], cases=len(report['cases']))))
    raise SystemExit(0 if report['passed'] else 1)
