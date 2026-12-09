"""Export finite C plans and check them with the bound producer's actual parser.

Only --build-info is called on the producer. The validator has no ROS or motor
dependencies. A pass proves file compatibility, not hardware admission.
"""
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import tempfile


FIELDS = ('time', 'axis', 'position', 'velocity', 'kp', 'kd', 'torque')


def file_ref(path):
    path = Path(path).resolve(strict=True)
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def write_c26_plan(path, target_at):
    """Validate all targets before creating a new seven-column source plan."""
    rows = []
    for i in range(13001):
        target = target_at(i)
        if (set(target) != {'mode', *FIELDS[2:]} or
                type(target['mode']) is not int or target['mode'] != 1 or
                any(type(target[k]) not in (int, float) or not math.isfinite(target[k])
                    for k in FIELDS[2:])):
            raise ValueError('Exact finite MIT position target required')
        rows.append(dict(time=i / 500., axis=3,
                         **{k: target[k] for k in FIELDS[2:]}))
    with Path(path).open('x', newline='') as output:
        writer = csv.DictWriter(output, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    return file_ref(path)


def validate(plan, source_binary, source_cpp, plan_header):
    """References bind the ELF and the source/header used for its build."""
    for reference in (source_binary, source_cpp, plan_header):
        if file_ref(reference['path']) != reference:
            raise ValueError('Bound source file changed')
    initial_plan = file_ref(plan)
    build = subprocess.run([source_binary['path'], '--build-info'], check=True,
                           capture_output=True, text=True, timeout=5)
    info = json.loads(build.stdout)
    if (info['source_sha256'] != source_cpp['sha256'] or
            info['plan_header_sha256'] != plan_header['sha256']):
        raise ValueError('ELF parser/source identity differs')
    validator = Path(__file__).with_suffix('.cpp').resolve(strict=True)
    with tempfile.TemporaryDirectory(prefix='c26-plan-parser-') as directory:
        binary = Path(directory) / 'validate'
        subprocess.run(['/usr/bin/g++', '-std=c++17', '-O2', '-I',
                        str(Path(plan_header['path']).parent), str(validator),
                        '-o', str(binary)], check=True, capture_output=True,
                       text=True, timeout=30)
        checked = subprocess.run([str(binary), initial_plan['path']],
                                 capture_output=True, text=True, timeout=5)
        if checked.returncode:
            raise ValueError(checked.stderr.strip())
        result = json.loads(checked.stdout)
    if file_ref(plan) != initial_plan or any(file_ref(v['path']) != v
            for v in (source_binary, source_cpp, plan_header)):
        raise ValueError('Plan or source changed during validation')
    return dict(result, plan=initial_plan, source_binary=source_binary,
                source_cpp=source_cpp, plan_header=plan_header,
                validator=file_ref(validator), checker=file_ref(__file__),
                hardware_admission=False, source_started=False)
