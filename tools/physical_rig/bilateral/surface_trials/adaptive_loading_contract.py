"""Pure parent binding helpers for the finite native-P C source."""
from pathlib import Path


def loading_arguments(config, monitor, output):
    a, c = config['controller_source'], config['c_source']
    if not isinstance(a, str) or not a or not isinstance(c, str) or not c or a == c:
        raise ValueError('Distinct nonempty A/C sources required')
    if monitor['controller_source'] != a or monitor['c_source'] != c:
        raise ValueError('Parent and monitor source binding differs')
    bus = monitor['bus_identity']
    if type(bus['epoch']) is not int or not 0 < bus['epoch'] < 1 << 64:
        raise ValueError('Invalid bus epoch')
    clients = bus['clients']
    if len(clients) != 3 or [v['axis'] for v in clients] != [1, 2, 3] or any(
            v['name'] != f'/motor_{v["axis"]}/motor_controller' or
            not isinstance(v['token'], str) or not v['token'] for v in clients) or \
            len({v['token'] for v in clients}) != 3:
        raise ValueError('Distinct ordered ABC bus clients required')
    trace = Path(output)/'loading-source.jsonl'
    if not trace.is_absolute():
        raise ValueError('Absolute trace path required')
    return ['--loading-epoch', str(bus['epoch']), '--loading-a-source', a,
            '--loading-a-token', clients[0]['token'], '--loading-c-token', clients[2]['token'],
            '--loading-trace', str(trace)]


def loading_summary_valid(summary, expected, output):
    try:
        return (summary['adaptive_loading'] is True and
                all(summary[key] == value for key, value in expected.items()) and
                summary['loading_trace'] == str(Path(output)/'loading-source.jsonl') and
                type(summary['loading_rows']) is int and summary['loading_rows'] > 0 and
                summary['loading_rows'] == summary['axes']['3']['plan_commands'] and
                type(summary['loading_completions']) is int and summary['loading_completions'] > 0 and
                type(summary['loading_warmup_gaps']) is int and summary['loading_warmup_gaps'] >= 0)
    except (KeyError, TypeError, ValueError):
        return False
