"""Pure proposal for private A/C receive scheduling; performs no system calls.

The caller must first verify the original directly owned domain209 process and
SHM thread identity. This proposal does not identify a thread or admit hardware.
It preserves the control thread's higher priority and all CPU assignments.
"""
from copy import deepcopy


def motor_receive_priority(role, selected):
    if role not in ('A', 'C', 'broker', 'world'):
        raise ValueError('Known private role required')
    result = deepcopy(selected)
    if role in ('broker', 'world'):
        return result
    expected = {'main': 3, 'SHM': 2, 'onset-target': 4, 'onset-control': 5}
    if (len(result) != len(expected)
            or {v.get('role') for v in result.values()} != set(expected)):
        raise ValueError('Complete unique verified motor thread roles required')
    cpu = 13 if role == 'A' else 14
    for tid, value in result.items():
        if (type(tid) is not int or tid <= 0
                or set(value) != {'role', 'priority', 'cpu'}
                or type(value['priority']) is not int
                or value['priority'] != expected[value['role']]
                or type(value['cpu']) is not int or value['cpu'] != cpu):
            raise ValueError('Original private motor scheduling required')
    for value in result.values():
        if value['role'] == 'SHM':
            value['priority'] = 4
    return result
