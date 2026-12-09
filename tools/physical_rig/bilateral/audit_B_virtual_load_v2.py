"""Saved-only timing/STOP comparison of the explicitly virtual B experiment."""
import argparse
import hashlib
import json
from pathlib import Path


def ref(path):
    return dict(path=str(path), sha256=hashlib.sha256(Path(path).read_bytes()).hexdigest())


def read(path):
    return json.loads(Path(path).read_text())


def pinned(value):
    assert ref(value['path']) == value
    return read(value['path'])


def rows(path):
    return [json.loads(line) for line in Path(path).open()]


def compact(row):
    return row['kind'] == 'RX' and row['can_id'] == 0 and row['length'] == 8 and row['data'][:2] in ('02', '12') and row['data'][2:6] not in ('0033', '0055', '00aa')


def review(path):
    result = read(path/'RESULT.json'); configuration = pinned(result['configuration'])
    assert result['completed'] and result['failure'] is None and result['physical_calls'] == 0
    assert configuration['domain'] == 209 and configuration['virtual_only']
    import yaml
    from named_B_lifecycle_v2 import validate_environment, validate_loaded_gap
    for job in configuration['jobs']:
        env=pinned(job['environment'])
        assert env.get('ROS_DOMAIN_ID')=='209' and env.get('ROS_LOCALHOST_ONLY')=='1'
        assert ref(job['parameters']['path'])==job['parameters']
        pars=next(iter(yaml.safe_load(Path(job['parameters']['path']).read_text()).values()))['ros__parameters']
        if job['role']=='B':
            validate_environment(job['binary'],env,private=True)
            validate_loaded_gap(job['binary'],(path/'B-maps.txt').read_text())
            assert pars['require_virtual_bus']is True and pars['physical_fault_observation']is False
        if job['role']=='broker':assert pars['backend']=='virtual' and pars['port']==''
    assert all(c['reaped'] and not c['forced'] and c['returncode'] == 0 for c in result['children'])
    assert result['virtual_coordinator_supplies_both_supervision_peers'] and not result['independent_fault_owners_qualified']
    wire = rows(path/'wire.jsonl'); states = rows(path/'states.jsonl'); targets = rows(path/'targets.jsonl')
    events = {e['kind']: e for e in result['events']}
    started, active_end = events['active_start']['at'], events['active_end']['at']
    competition = events['competition_start']['at']
    assert all(s['simulated'] for s in states)
    active = [s for s in states if started+.05 <= s['at'] < active_end]
    assert active and all(s['status'] == 1 and s['phase'] == 2 and not s['host_fault'] and not s['device_fault'] for s in active)
    assert any(s['applied'] > 0 and s['target_active'] and s['active_source'] == configuration['source'] for s in active)
    assert all(b['sequence'] == a['sequence']+1 and b['at'] > a['at'] for a,b in zip(targets,targets[1:]))
    stop = next(e['at'] for e in result['events'] if e['kind'] == 'request' and e['operation'] == 2)
    fd = next(r for r in wire if r['kind'] == 'TX' and r['can_id'] == 2 and r['data'] == 'fffffffffffffffd' and r['received_steady']/1e9 >= stop)
    off = next(r for r in wire if compact(r) and r['data'].startswith('02') and r['received_steady'] >= fd['received_steady'])
    assert 0 <= off['received_steady']/1e9-stop <= .040
    end = events['off_tail_end']['at']
    assert end-events['off_confirmed']['at'] >= 2.
    tail = [r for r in wire if compact(r) and off['received_steady'] <= r['received_steady'] <= end*1e9]
    assert tail and all(r['data'].startswith('02') for r in tail)
    assert (tail[-1]['received_steady']-tail[0]['received_steady'])/1e9 >= 2.
    assert all(s['phase'] == s['status'] == 0 and not s['target_active'] and not s['active_source']
               for s in states if events['off_confirmed']['at'] <= s['at'] <= end)
    trace = read(path/'THREADS.json')
    spawn = read(path/'B-SPAWN.json')
    assert trace['passed'] and trace['pid'] == spawn['pid'] and trace['start_ticks'] == spawn['start_ticks']
    assert dict(path=trace['binary'], sha256=trace['binary_sha256']) == spawn['binary']
    schedule = read(path/'SCHEDULING.json')
    if configuration['mode'] == 'rt':
        assert schedule['passed'] and schedule['rttime'] == [100000, 100000]
        assert set(schedule['before']) == set(schedule['after'])
        for tid, value in schedule['after'].items():
            expected = dict(schedule['before'][tid])
            if tid in schedule['selected']:
                expected.update(policy=1073741826, priority=schedule['selected'][tid])
            assert value == expected and value['affinity'] == [14]
        assert all(r['returncode'] == 0 for r in schedule['requests'])
        for role,v in trace['threads'].items():
            assert v['policy'] == schedule['after'][str(v['tid'])]['policy']
            assert v['priority'] == schedule['after'][str(v['tid'])]['priority']
    else:
        assert all(v['policy'] == v['priority'] == 0 for v in trace['threads'].values())
    statistics = {}
    for name, lo, hi in [('nominal', started, competition), ('competition', competition, active_end)]:
        item = {}
        for kind in ('TX','RX'):
            selected = sorted(r['received_steady'] for r in wire if lo*1e9 <= r['received_steady'] <= hi*1e9
                and ((kind == 'TX' and r['kind'] == kind and r['can_id'] == 2 and not r['data'].startswith('ffffffffffffff'))
                     or (kind == 'RX' and compact(r) and r['data'].startswith('12'))))
            gaps = sorted((b-a)/1e6 for a,b in zip(selected,selected[1:]))
            assert gaps and min(gaps) >= 0
            item[kind] = dict(frames=len(selected), maximum_gap_ms=max(gaps), p99_gap_ms=gaps[int(len(gaps)*.99)],
                              gaps_at_least_6ms=sum(g>=6 for g in gaps))
        ss = [s for s in states if lo <= s['at'] <= hi]
        item['maximum_observed_control_period_ms'] = max(s['period_ms'] for s in ss)
        tt = [t for t in trace['samples'] if lo*1e9 <= t['before_ns'] <= hi*1e9]
        item['thread_window_s'] = (tt[-1]['before_ns']-tt[0]['before_ns'])/1e9
        item['control_cpu_ms'] = (tt[-1]['threads']['motor-control']['cpu_ns']-tt[0]['threads']['motor-control']['cpu_ns'])/1e6
        item['control_runqueue_wait_ms'] = (tt[-1]['threads']['motor-control']['runqueue_wait_ns']-tt[0]['threads']['motor-control']['runqueue_wait_ns'])/1e6
        statistics[name] = item
    return dict(passed=True, configuration=result['configuration'], result=ref(path/'RESULT.json'),
        evidence=[ref(path/n) for n in ('wire.jsonl','states.jsonl','targets.jsonl','THREADS.json','B-SPAWN.json','SCHEDULING.json','B.log','B-maps.txt')],
        statistics=statistics, targets=len(targets), STOP=dict(requested=stop, raw_fd=fd, raw_off=off,
            first_disabled_receive_ms=off['received_steady']/1e9*1000-stop*1000,
            raw_disabled_tail_s=(tail[-1]['received_steady']-tail[0]['received_steady'])/1e9),
        shutdown_log_warns_unconfirmed_disable='Shutdown disable unconfirmed' in (path/'B.log').read_text(),
        shutdown_scope='Raw STOP and disabled tail qualified before process signalling; later SIGINT ROS-context shutdown warning retained, not claimed clean shutdown acknowledgement.',
        actual_AB980_failure_reproduced=False, physical_qualification=False, hardware_admission=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ordinary', type=Path, required=True)
    parser.add_argument('--rt', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    ordinary, rt = review(args.ordinary.resolve()), review(args.rt.resolve())
    a,b = pinned(ordinary['configuration']), pinned(rt['configuration'])
    assert [j['binary'] for j in a['jobs']] == [j['binary'] for j in b['jobs']]
    assert all(a[k] == b[k] for k in ('environment','domain','source','target_frequency_hz','normal_duration_s','competition_duration_s','off_tail_s','driver_cpu','observer_cpu','fixture_cpu'))
    import yaml
    for x,y in zip(a['jobs'],b['jobs']):
        assert x['role']==y['role'] and x['environment']==y['environment']
        normalized=[]
        for j,c in ((x,a),(y,b)):
            normalized.append(yaml.safe_load(Path(j['parameters']['path']).read_text().replace(c['namespace'],'/comparison')))
        assert normalized[0]==normalized[1]
    result = dict(passed=True, source=ref(Path(__file__).resolve()), ordinary=ordinary, rt=rt,
        same_binaries_and_declared_workload=True, physical_calls=0,
        independent_fault_qualification=False, actual_AB980_failure_reproduced=False,
        conclusion='Actual named B with selected GAP preload and ASYNC publication completed both virtual protocols; measured timing is one finite comparison, not a worst-case or hardware guarantee.',
        required_next='Bind a concrete physical scheduling layout and original startup/restoration integration before any physical test.')
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False); stream.write('\n')
    print(json.dumps(dict(passed=True, ordinary=ordinary['statistics'], rt=rt['statistics'],
                          STOP_ms=[ordinary['STOP']['first_disabled_receive_ms'],rt['STOP']['first_disabled_receive_ms']],
                          physical_calls=0)))
