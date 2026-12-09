"""Pure layout check shared by real entry validation and schema-only fixtures."""
import os


def validate(pid, threads):
    states = {int(tid): value for tid, value in threads.items()}
    if pid not in states:
        raise ValueError('Named B main thread missing')
    selected = {pid: 3}
    for name, priority in [('motor-control', 5), ('motor-target', 4), ('motor-feedback', 1)]:
        tids = [tid for tid, value in states.items() if value['name'] == name]
        if len(tids) != 1 or tids[0] == pid:
            raise ValueError('Unique named B role required: ' + name)
        selected[tids[0]] = priority
    rr = os.SCHED_RR | os.SCHED_RESET_ON_FORK
    receivers = [tid for tid, value in states.items() if tid not in selected
                 and value['policy'] == rr and value['priority'] == 2]
    if not 1 <= len(receivers) <= 2:
        raise ValueError('One or two named B DDS data receivers required')
    selected.update({tid: 2 for tid in receivers})
    for tid, value in states.items():
        if (type(value['priority']) is not int or value['affinity'] != [14]
                or value['policy'] != (rr if tid in selected else os.SCHED_OTHER)
                or value['priority'] != selected.get(tid, 0)):
            raise ValueError('Named B role policy or CPU differs')
    return True
