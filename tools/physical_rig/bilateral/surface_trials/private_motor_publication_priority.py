"""Pure selection of the verified C publication thread; no scheduling or I/O.

The caller retains exact process/binary/domain ownership checks and verifies the
complete resulting thread policies before any private graph can enable output.
"""
from copy import deepcopy
import os


def motor_publication_priority(role, pid, before, selected):
    if role not in ('A', 'C', 'broker', 'world'):
        raise ValueError('Known private role required')
    if type(pid) is not int or pid <= 0 or pid not in before:
        raise ValueError('Exact owning process main thread required')
    found = [tid for tid, value in before.items() if value.get('name') == 'onset-publish']
    result = deepcopy(selected)
    if role != 'C':
        if found:
            raise ValueError('Publication candidate is C-only')
        return result
    expected = {'main': 3, 'SHM': 4, 'onset-target': 4, 'onset-control': 5}
    if len(result) != 4 or {v.get('role') for v in result.values()} != set(expected):
        raise ValueError('Complete original C thread selection required')
    for tid, value in result.items():
        if (type(tid) is not int or tid <= 0 or tid not in before
                or set(value) != {'role', 'priority', 'cpu'}
                or type(value['priority']) is not int
                or value['priority'] != expected[value['role']]
                or type(value['cpu']) is not int or value['cpu'] != 14):
            raise ValueError('Original C priorities and CPU14 required')
    if result.get(pid, {}).get('role') != 'main':
        raise ValueError('Selected main must match the exact owning PID')
    if len(found) != 1 or type(found[0]) is not int or found[0] <= 0 or found[0] in result:
        raise ValueError('One unique nonoverlapping C publication thread required')
    tid = found[0]
    if (before[tid].get('policy') != os.SCHED_OTHER
            or before[tid].get('priority') != 0
            or 14 not in before[tid].get('affinity', [])):
        raise ValueError('Ordinary publisher with available C CPU14 required')
    result[tid] = dict(role='onset-publish', priority=3, cpu=14)
    return result
