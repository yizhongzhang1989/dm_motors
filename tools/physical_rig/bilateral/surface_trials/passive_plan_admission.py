"""Read-only binding of offline parser evidence to a passive physical task."""
import json
from pathlib import Path
import source_plan_preflight as parser


def check(config, evidence):
    def checked(reference):
        if (set(reference) != {'path', 'sha256'} or
                parser.file_ref(reference['path']) != reference):
            raise ValueError('Parser evidence file changed')
        return Path(reference['path'])

    result = json.loads(checked(evidence).read_text())
    expected = dict(passed=True, rows=13001, duration=26, axis=3,
                    hardware_admission=False, source_started=False)
    if any(type(result.get(k)) is not type(v) or result[k] != v
           for k, v in expected.items()):
        raise ValueError('Complete offline C26 parser evidence required')
    for key in ('plan', 'source_binary', 'source_cpp', 'plan_header',
                'validator', 'checker'):
        checked(result[key])
    checked(config['plan'])
    checked(config['source_binary'])
    if (result['plan']['sha256'] != config['plan']['sha256'] or
            result['source_binary'] != config['source_binary']):
        raise ValueError('Parser evidence belongs to another plan or source')
    if result['checker']['sha256'] != parser.file_ref(parser.__file__)['sha256']:
        raise ValueError('Parser checker implementation differs')
    return result
