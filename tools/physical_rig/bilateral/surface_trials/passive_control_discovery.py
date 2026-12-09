"""Read-only discovery gate for the finite passive parent's control requests.

Creating a subscription does not establish a match to a new publisher. Wait
for the owned observers and driver before the first one-shot capability query.
The caller supplies its existing startup deadline; this gate cannot extend it.
"""
from collections import Counter


def expected_readers(axis, parent_pid, monitor_pid, recorder_pid):
    if axis not in (1, 2, 3) or any(type(p) is not int or p <= 0
                                   for p in (parent_pid, monitor_pid, recorder_pid)):
        raise ValueError('Known axis and owned process identities required')
    if len({parent_pid, monitor_pid, recorder_pid}) != 3:
        raise ValueError('Independent parent, monitor and recorder required')
    return ((f'/motor_{axis}', 'motor_controller'),
            ('/', f'ac_parent_source_{parent_pid}'),
            ('/', f'ac_monitor_source_{monitor_pid}'),
            ('/', f'passive_reference_record_{recorder_pid}'))


def evaluate(information, matched, expected):
    identities = Counter((x.node_namespace, x.node_name) for x in information
                         if x.topic_type == 'dm_motor_interfaces/msg/MotorRequest')
    return (type(matched) is int and matched >= len(expected)
            and all(identities[x] == 1 for x in expected))


def observe(node, publishers, parent_pid, monitor_pid, recorder_pid):
    if set(publishers) != {1, 2, 3}:
        raise ValueError('All three control publishers required')
    rows = {}
    for axis, publisher in publishers.items():
        expected = expected_readers(axis, parent_pid, monitor_pid, recorder_pid)
        information = node.get_subscriptions_info_by_topic(publisher.topic_name)
        matched = publisher.get_subscription_count()
        rows[str(axis)] = dict(
            matched=matched, expected=[list(x) for x in expected],
            ready=evaluate(information, matched, expected))
    return dict(ready=all(x['ready'] for x in rows.values()), axes=rows)
