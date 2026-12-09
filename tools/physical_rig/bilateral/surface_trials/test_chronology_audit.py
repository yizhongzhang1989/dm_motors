"""Independent audit rejects corrupted online evidence and wire chronology."""
import ast
import copy
import json
from pathlib import Path

import pytest
from test_final_chronology import fixture, ROOT, TRIAL
import chronology_audit_source
import chronology_source


def audit_fixture():
    g,p,row,end=fixture();assert g.accept(p,row,end+.0039,13000)=='confirmed'
    data=json.loads((TRIAL/'result.json').read_text())
    original=(ROOT/'resume-20261118-contact/full-audit-K500-306/audit.py').read_text()
    modified=chronology_audit_source.install(original)
    node=next(n for n in ast.walk(ast.parse(modified))if isinstance(n,ast.FunctionDef)and n.name=='active_or_raw_proved')
    r=copy.deepcopy(row);e=g.report()['rows'][0]['evidence'];r['_raw']={'data_hex':e['raw']['data']};r['_status']=1
    actions=[]
    for t in g.tx:
        raw=bytes.fromhex(t['data']);special=raw[:7]==b'\xff'*7
        codes=(raw[0]*256+raw[1],raw[2]*16+(raw[3]>>4),(raw[3]&15)*256+raw[4],raw[5]*16+(raw[6]>>4),(raw[6]&15)*256+raw[7])
        actions.append(dict(_time=t['time'],data_hex=t['data'],_kind=('FD'if raw[7]==0xfd else'FC')if special else'MIT',_codes=codes,_compatible_sequences=[13000]))
    scope=dict(chronology=g.report(),start=end-26,end=end,actions={3:actions},overlaps=[],ZERO=(32767,2047,0,0,2047),config={'c_source':p.sources[3]},source_evidence={'source_request':e['source_publication'],'source_request_id':1<<62},wire_evidence={'first_raw_zero':p.neutral_first},mon_c={'neutral_request':p.neutral_request,'neutral_reply':p.neutral_reply},parent_c=data['c26'])
    exec(compile(ast.Module(body=[node],type_ignores=[]),'<independent chronology audit>','exec'),scope)
    return scope,r


def test_audit_independently_joins_online_proof_and_raw_actions():
    scope,r=audit_fixture();assert scope['active_or_raw_proved'](3,r)
    assert len(scope['overlaps'])==1


@pytest.mark.parametrize('fault',['wrong_packet','wrong_target','early_fd','late_proof','late_parent_ack','changed_sample','too_old','unmatched_sequence','changed_interval','missing_pair','late_clock'])
def test_audit_rejects_bad_evidence(fault):
    s,r=audit_fixture();entry=s['chronology']['rows'][0];e=entry['evidence']
    if fault=='wrong_packet':e['raw']['data']='00'*8
    elif fault=='wrong_target':e['active_tx']['data']='00'*8
    elif fault=='early_fd':s['actions'][3].append(dict(_time=s['end']-.0001,_kind='FD'))
    elif fault=='late_proof':e['proved_at']=s['end']+.005
    elif fault=='late_parent_ack':s['parent_c']['neutral_reply']['observed_at']=s['end']+.005
    elif fault=='changed_sample':entry['sample']['torque']+=.01
    elif fault=='too_old':entry['callback']=r['receive_time']+.021
    elif fault=='unmatched_sequence':
        next(t for t in s['actions'][3]if t['_time']==e['active_tx']['time'])['_compatible_sequences']=[]
    elif fault=='changed_interval':e['source_publication_interval']['lower']-=.001
    elif fault=='missing_pair':del s['mon_c']['neutral_request']['source_clock_before_ns']
    elif fault=='late_clock':s['mon_c']['neutral_request']['source_clock_after_ns']=int((s['end']+.0041)*1e9)
    assert not s['active_or_raw_proved'](3,r)


def test_install_preserves_physical_and_native_guard_blocks():
    original=(ROOT/'shelf-bound-K500-308/monitor/stop_monitor.DRAFT.py').read_text()
    changed=chronology_source.install(original);ast.parse(changed)
    for begin,end in [('        values = dict(speed=abs(row[',"        if row['target_active']:"),('        stamp, actual = latest_at_or_before(', '\n    def tx(')]:
        assert original[original.index(begin):original.index(end,original.index(begin))]==changed[changed.index(begin):changed.index(end,changed.index(begin))]
    for name in ('fresh','native_estimate','within_origin_bin','controller_stop_needed'):
        def find(s):return ast.dump(next(n for n in ast.walk(ast.parse(s))if isinstance(n,ast.FunctionDef)and n.name==name))
        assert find(original)==find(changed)
    assert original.count('create_publisher(')==changed.count('create_publisher(')
