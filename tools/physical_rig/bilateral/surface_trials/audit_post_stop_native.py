"""Independent raw-wire audit of a finite post-FD native80 observer."""
import argparse
import bisect
import json
import math
import struct
from pathlib import Path
from post_stop_native import ref, write
from snapshot_raw_lineage import join as join_snapshots


def audit(folder, snapshot_contract=None):
    folder = Path(folder)
    result = json.loads((folder/'RESULT.json').read_text())
    assert result['completed'] and result['error'] is None and not result['errors']
    assert result.get('finish_kind', 'post_fd_native') == 'post_fd_native', 'Startup-only capture cannot qualify a coast'
    assert ref(folder/'records.jsonl') == result['records']
    rows = [json.loads(line) for line in (folder/'records.jsonl').open()]
    cfg = result['configuration']
    clamped_axes = set()
    mappings = {}
    if snapshot_contract is not None:
        contract = json.loads(Path(snapshot_contract).read_text())
        assert contract['observer_result'] == ref(folder/'RESULT.json')
        item = contract['prior_source_pins']; assert ref(item['path']) == item
        source_pins = json.loads(Path(item['path']).read_text())['files']
        parent = fixture = None
        if cfg['private']:
            item = contract['fixture_result']; assert ref(item['path']) == item
            fixture = json.loads(Path(item['path']).read_text())
            assert fixture['completed'] and fixture['configuration']['namespace'] == cfg['namespace']
        else:
            item = contract['execution_config']; assert ref(item['path']) == item
            parent = json.loads(Path(item['path']).read_text())
            from ac_independent_binding import contract_digest
            assert parent['contract'] == contract_digest(parent) and parent['hardware_admission'] is True
            assert parent['core_processes'] == cfg['core'] and cfg['namespace'] == '' and cfg['bus'] == '/can/main'
            assert cfg['active_sources'] == {'1': parent['a_source'], '3': parent['c_source']}
            assert cfg['source'] == parent['post_stop_reader_source']
            item = parent['post_stop_observer']['config']; assert ref(item['path']) == item
            assert json.loads(Path(item['path']).read_text()) == cfg
            assert Path(parent['post_stop_observer']['output']).resolve() == folder.resolve()
        for axis, source in contract['axes'].items():
            if fixture is not None:
                job = next(j for j in fixture['configuration']['jobs'] if j.get('axis') == int(axis))
                assert job['binary'] == source['binary']
            else:
                drivers = [j for j in cfg['core'] if f'__ns:=/motor_{axis}' in j['args']]
                assert len(drivers) == 1 and drivers[0]['program'] == source['binary']['path']
                assert drivers[0]['program_sha256'] == source['binary']['sha256']
                mappings[int(axis)] = {k: parent['identities'][axis][k] for k in ('pmax', 'vmax', 'tmax', 'direction')}
            for key in ('runtime', 'motor_node', 'binary'):
                assert ref(source[key]['path']) == source[key] and source_pins[source[key]['path']] == source[key]['sha256']
            assert Path(source['runtime']['path']).read_text().count('m.last_feedback = std::min(now, received); ++m.state.feedback_count;') == 1
            assert Path(source['motor_node']['path']).read_text().count('msg.feedback_receive_time = state.feedback_age < 0 ? -1 : time - state.feedback_age;') == 1
            clamped_axes.add(int(axis))
    begin, end = result.get('watch_ns', result['ready_ns']), result['finished_ns']
    assert begin is not None and result['ready_ns'] <= begin < end
    tx = {r['value']['received_steady']:r['value'] for r in rows if r['kind']=='wire_tx'}
    rx = {r['value']['received_steady']:r['value'] for r in rows if r['kind']=='wire_rx'}
    assert len(tx) == sum(r['kind']=='wire_tx' for r in rows)
    assert len(rx) == sum(r['kind']=='wire_rx' for r in rows)
    submissions = [r['value'] for r in rows if r['kind']=='submission']
    axes, feedback, off_times = {}, {}, {}
    for a in (1,3):
        own = [(t,v) for t,v in tx.items() if begin<=t<=end and v['can_id']==a]
        fc = [t for t,v in own if v['data']==[255]*7+[252]]
        fd = [t for t,v in own if v['data']==[255]*7+[253]]
        assert len(fc)==1 and fd and fc[0]<fd[0]
        assert all(v['data']==[255]*7+[253] for t,v in own if t>=fd[0]), 'Output after actual FD'
        assert any(t>fc[0] and t<fd[0] and v['data'][:7]!=[255]*7 for t,v in own)
        g = result['gates'][str(a)]
        assert g['fc']==fc[0] and g['fd']==fd[0]
        requests = [r for r in result['requests'] if r['axis']==a]
        replies = [r for r in rows if r['kind']=='reply' and r['axis']==a and r['value']['client_id']==cfg['source']]
        assert len(requests)==len(replies)==len(g['attempts']) and 1<=len(requests)<=10
        successes = []
        for request, attempt in zip(requests,g['attempts']):
            q = request['value']
            assert q['kind']==12 and q['operation']==1 and q['duration']==2.1 and q['addresses']==[80] and q['valid_for']==.05
            assert not any(q[k] for k in ('write','raw_values','token','owner','mode','data','value','task_id','operation_id'))
            assert request['sent_ns']==attempt['sent_ns'] and fd[0]<request['sent_ns']<fd[0]+40_000_000
            rr = [r for r in replies if r['value']['request_id']==q['request_id']]
            assert len(rr)==1 and rr[0]['host_ns']==attempt['reply_ns']
            assert 0<=attempt['reply_ns']-attempt['sent_ns']<20_000_000
            if rr[0]['value']['success']:
                successes.append(attempt)
            else:
                assert 'disabled observation requires fresh idle disabled MIT axis' in rr[0]['value']['message']
        assert len(successes)==1 and successes[0]==g['accepted']==g['attempts'][-1], 'Accepted session renewed'
        req = successes[0]
        states = [r for r in rows if r['kind']=='state' and r['axis']==a and fd[0]<r['host_ns']<=req['sent_ns']]
        assert any(s['value']['phase']==s['value']['status']==0 and not(s['value']['target_active'] or s['value']['active_source'])
                   and round(s['value']['feedback_receive_time']*1e9)>fd[0] for s in states), 'ARM before observed off state'
        samples = [r['value'] for r in rows if r['kind']=='disabled_observation' and r['axis']==a]
        assert len(samples)==result['observations'][str(a)] and len(samples)>=150
        for v in samples:
            assert v['valid'] and v['state']==1 and not v['session_locked'] and not v['device_sample_time_known']
            assert v['source_id']==cfg['source'] and v['motor_id']==a and v['bus_epoch']==cfg['epoch']
            assert v['mapping_p']==12.5 and v['direction']==1. and v['software_offset']==0.
            assert req['sent_ns']<=v['requested_steady']<=v['tx_steady']<v['rx_steady']<=v['completed_steady']<=req['reply_ns']+2_100_000_000
            assert v['completed_steady']-v['requested_steady']<20_000_000
            assert tx[v['tx_steady']]['can_id']==2047 and tx[v['tx_steady']]['data']==[a,0,51,80,0,0,0,0]
            f = rx[v['rx_steady']]
            assert f['can_id']==0 and f['data'][:4]==[a,0,51,80]
            value = struct.unpack('<f',bytes(f['data'][4:]))[0]
            assert math.isfinite(value) and value==v['native_position'] and int.from_bytes(bytes(f['data'][4:]),'little')==v['raw_value']
            matches = [s for s in submissions if s['frame']['data']==tx[v['tx_steady']]['data'] and s['priority']==3 and v['requested_steady']<=s['sent_steady']<=v['tx_steady']]
            token = cfg['tokens'][cfg['namespace']+f'/motor_{a}/motor_controller']
            assert len(matches)==1 and not matches[0]['active'] and matches[0]['token']==token
        times = [v['rx_steady'] for v in samples]
        assert all(0<b-a<20_000_000 for a,b in zip(times,times[1:]))
        assert times[-1]>=fd[0]+2_000_000_000 and end>req['reply_ns']+2_200_000_000
        compact = sorted(t for t,v in rx.items() if v['can_id']==0 and v['data'][0]==a and not(v['data'][1]==0 and v['data'][2]in(51,85,170)) and t>fd[0])
        assert compact and compact[0]<req['sent_ns']
        off_times[a] = compact[0]
        axes[str(a)] = dict(samples=len(samples),attempts=len(requests),fd_ns=fd[0],off_rx_ns=compact[0],first_rx_ns=times[0],
                            fd_to_first_native_ms=(times[0]-fd[0])/1e6,off_to_ARM_ms=(req['sent_ns']-compact[0])/1e6,
                            ARM_to_first_native_ms=(times[0]-req['sent_ns'])/1e6,
                            native_span_ms=(times[-1]-times[0])/1e6,max_native_gap_ms=max(b-a for a,b in zip(times,times[1:]))/1e6,
                            max_native_completion_ms=max(v['completed_steady']-v['requested_steady'] for v in samples)/1e6)
    common_off = max(off_times.values())
    assert end-common_off>=2_000_000_000
    for a in (1,2,3):
        frames = sorted((t,v) for t,v in rx.items() if v['can_id']==0 and v['data'][0]&15==a and not(v['data'][1]==0 and v['data'][2]in(51,85,170)))
        window = [(t,v) for t,v in frames if begin<=t<=end]
        assert window[0][0]-begin<20_000_000 and end-window[-1][0]<20_000_000
        assert all(0<b[0]-a[0]<20_000_000 for a,b in zip(window,window[1:]))
        assert all(v['data'][0]>>4==0 for t,v in window if a==2 or t>=common_off)
        states = [r for r in rows if r['kind']=='state' and r['axis']==a and begin<=r['host_ns']<=end]
        for row in states:
            s = row['value']
            assert s['simulated']==cfg['private'] and not s['host_fault'] and not s['device_fault']
        lineage = join_snapshots(states, frames, a in clamped_axes, mappings.get(a))
        feedback[str(a)] = dict(compact_count=len(window),max_gap_ms=max(b[0]-a[0] for a,b in zip(window,window[1:]))/1e6,**lineage)
    assert all(v['can_id']!=2 or v['data']==[255]*7+[253] for t,v in tx.items() if begin<=t<=end)
    for t,v in tx.items():
        if common_off<=t<=end and v['can_id'] not in (1,2,3):
            d=v['data']
            assert v['can_id']==2047 and d[0]in(1,2,3) and d[1]==0 and ((d[2]==204 and d[3:]==[0]*5) or (d[2:4]==[51,80] and d[0]in(1,3) and d[4:]==[0]*4))
    return dict(passed=True,result=ref(folder/'RESULT.json'),records=result['records'],source=ref(__file__),axes=axes,feedback=feedback,
                snapshot_contract=ref(snapshot_contract) if snapshot_contract is not None else None,
                no_enable_target_write_by_observer=True,private_fixture_only=cfg['private'] or cfg.get('private_protocol_fixture',False),hardware_qualification=False,
                scope='Host FD-to-native blind interval measured, raw bits and request ownership joined. Sensor device sample time remains unknown. No physical coast or usability claim.')


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('folder');parser.add_argument('output');parser.add_argument('--snapshot-contract');args=parser.parse_args()
    result=audit(args.folder,args.snapshot_contract);write(args.output,result);print(json.dumps(result['axes']),flush=True)
