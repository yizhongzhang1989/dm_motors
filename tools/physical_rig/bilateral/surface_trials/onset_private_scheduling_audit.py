"""Saved-only private scheduling evidence, joined to executed driver traces."""
import csv
import hashlib
import json
from pathlib import Path


def read(path):
    return json.loads(Path(path).read_text())


def ref(path):
    path = Path(path)
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def pinned(reference):
    assert ref(reference['path']) == reference
    return read(reference['path'])


def review(folder):
    p = Path(folder)
    c, parent = read(p/'config.json'), read(p/'RESULT.json')
    assert c['virtual'] and c['domain'] == 209 and c['prefix'] == '/session287/ac_onset'
    assert parent['config'] == ref(p/'config.json')
    assert not parent['actual_hardware_changed']
    specification = c['private_thread_scheduling']
    preparation = pinned(specification['preparation'])
    assert preparation['passed'] and not preparation['hardware_admission']
    assert preparation['source'] == specification['helper'] == ref(specification['helper']['path'])
    layouts = {
        'broker': {'main': [0, 3], 'ordinary': 1},
        'A': {'main': [4, 3], 'onset-control': [2, 5], 'onset-target': [3, 4], 'ordinary': 5},
        'C': {'main': [8, 3], 'onset-control': [6, 5], 'onset-target': [7, 4], 'ordinary': 9},
    }
    assert specification['layout'] == layouts
    driver = pinned(c['private_driver_trace']['build'])
    assert driver['passed'] and driver['private_domain'] == 209 and not driver['hardware_admission']
    assert driver['binary'] == c['private_driver_trace']['binary'] == ref(driver['binary']['path'])
    roles = {}
    for role, layout in layouts.items():
        record = read(p/(role+'-THREAD-SCHEDULING.json'))
        spawn = read(p/(role+'-SPAWN.json'))
        main = str(spawn['pid'])
        assert record['pid'] == spawn['pid'] and record['start_ticks'] == spawn['start_ticks']
        assert record['role'] == role and record['layout'] == layout
        assert record['domain'] == 209 and record['synchronous_publication'] and not record['hardware_admission']
        assert record['binary'] == ref(spawn['command'][0])
        assert record['rttime'] == [100000, 100000]
        before, after = record['before'], record['after']
        assert set(before) == set(after) and main in before and len(before) > 1
        assert all(v['policy'] == 0 and v['priority'] == 0 for v in before.values())
        selected = {main: dict(zip(('cpu', 'priority'), layout['main']))}
        named = {}
        for name in ('onset-control', 'onset-target'):
            if name in layout:
                tids = [tid for tid, v in before.items() if v['name'] == name]
                assert len(tids) == 1 and tids[0] != main
                named[name] = tids[0]
                selected[tids[0]] = dict(zip(('cpu', 'priority'), layout[name]))
        assert record['selected'] == selected
        for tid, value in after.items():
            expected = dict(before[tid], policy=0, priority=0, affinity=[layout['ordinary']])
            if tid in selected:
                expected.update(policy=1073741826, priority=selected[tid]['priority'],
                                affinity=[selected[tid]['cpu']])
            assert value == expected
        requests = record['requests']
        assert len(requests) == len(selected)
        for request, (tid, setting) in zip(requests, selected.items()):
            assert request['command'] == [record['launcher']['path'], '--system', '--timeout=100ms', 'call',
                                         'org.freedesktop.RealtimeKit1', '/org/freedesktop/RealtimeKit1',
                                         'org.freedesktop.RealtimeKit1', 'MakeThreadRealtimeWithPID', 'ttu',
                                         main, tid, str(setting['priority'])]
            assert request['returncode'] == 0 and request['finished'] >= request['started']
        trace = None
        if named:
            path = p/(role+'-driver-trace.csv')
            assert c['private_driver_trace']['traces'][role] == str(path)
            counts = {1: 0, 10: 0, 40: 0}
            count = 0
            with path.open() as stream:
                for row in csv.DictReader(stream):
                    assert int(row['index']) == count
                    count += 1
                    kind = int(row['kind'])
                    if kind in (1, 2, 3):
                        assert row['tid'] == named['onset-target']
                    elif kind in (10, 11, 12, 14, 15, 16, 17, 18, 19, 23):
                        assert row['tid'] == named['onset-control']
                    elif kind in (40, 41, 42, 43):
                        assert row['tid'] == main
                    if kind in counts:
                        counts[kind] += 1
            assert counts[10] > 0 and counts[40] > 0
            assert f'PRIVATE_DRIVER_TRACE records={count} capacity=300000 complete=1' in (p/(role+'.log')).read_text()
            trace = dict(pin=ref(path),events=count,thread_role_counts=counts)
        roles[role] = dict(record=ref(p/(role+'-THREAD-SCHEDULING.json')), trace=trace)
    # Also bind the original isolated source and guardian, whose review must not
    # disappear when a diagnostic driver wrapper replaces the default wrapper.
    for role, cpu, middleware, priority in [('source', 12, 13, 5), ('guardian', 14, 15, 4)]:
        record = read(p/(role.upper()+'-SCHEDULING.json'))
        spawn = read(p/(role+'-SPAWN.json'))
        assert record['pid'] == spawn['pid'] and record['start'] == spawn['start_ticks']
        assert record['realtime'] and record['selected_cpu'] == cpu and record['middleware_cpu'] == middleware
        assert set(record['before']) == set(record['after']) and len(record['after']) > 1
        for tid, value in record['after'].items():
            expected = dict(policy=0, priority=0, affinity=[middleware])
            if int(tid) == spawn['pid']:
                expected = dict(policy=1073741826, priority=priority, affinity=[cpu])
            assert value == expected
        roles[role] = dict(record=ref(p/(role.upper()+'-SCHEDULING.json')))
    unchanged = read(p/'ACTUAL-SCHEDULING-UNCHANGED.json')
    assert unchanged['passed'] and unchanged['before'] == unchanged['after']
    end = p/'THREAD-SCHEDULING-END.json'
    if end.exists():
        final = read(end)
        assert set(final) == set(layouts)
        for role in layouts:
            assert final[role] == read(p/(role+'-THREAD-SCHEDULING.json'))['after']
    return dict(passed=True, roles=roles, actual_unchanged=ref(p/'ACTUAL-SCHEDULING-UNCHANGED.json'),
                end_snapshot=ref(end) if end.exists() else None,
                scope='Exact startup scheduling joined to executed target/control/state thread IDs; final thread snapshot only when recorded. This does not establish a worst-case latency bound.',
                configuration=ref(p/'config.json'), source=ref(__file__), hardware_admission=False)
