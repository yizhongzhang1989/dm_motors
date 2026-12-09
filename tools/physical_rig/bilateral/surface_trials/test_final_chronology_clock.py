"""Actual AB484 clock regression; delivery schedule is explicitly offline only."""
import ast
import copy
from collections import deque
import json
import math
from functools import lru_cache
from pathlib import Path
from types import SimpleNamespace

import pytest
from final_chronology import FinalSampleChronology, ZERO
from final_chronology_clock_source import install,align_coverage_phases


@lru_cache(maxsize=1)
def installed_class():
    saved=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session502-contact-supervisor001/monitor/stop_monitor.DRAFT.py')
    tree=ast.parse(install(saved.read_text()))
    node=next(n for n in tree.body if isinstance(n,ast.ClassDef)and n.name=='FinalSampleChronology')
    from source_clock_interval import publication_interval,overlaps
    scope=dict(deque=deque,copy=copy,math=math,ZERO=ZERO,final_publication_interval=publication_interval,final_clock_overlaps=overlaps)
    exec(compile(ast.Module(body=[node],type_ignores=[]),'<installed chronology>','exec'),scope)
    return scope['FinalSampleChronology']


def fixture(cls=FinalSampleChronology):
    data=json.loads(Path(__file__).with_name('final_chronology_ab484.json').read_text())
    g=cls(dict(master_id=0,direction=1.,pmax=12.5,vmax=50.,tmax=10.))
    p=SimpleNamespace(failure=None,plan_started=data['end']-26,
        sources={3:data['neutral_request']['client_id']},
        neutral_request=data['neutral_request'],neutral_reply=data['neutral_reply'],
        neutral_first=data['first_zero'],plan_end=data['end'],
        binding=SimpleNamespace(event_time=data['end'],verified={'endpoint':data['end']}))
    for row in data['frames']:
        frame=dict(row,data=list(bytes.fromhex(row['data_hex'])))
        observed=data['zero_observed']if row['data_hex']==ZERO else row['host_ns']*1e-9
        (g.record_rx if row['kind']=='RX'else g.record_tx)(frame,observed)
    return g,p,data['entry']['sample'],data['entry']['callback'],data['end']


def test_ab484_old_scalar_is_early_but_paired_interval_is_after_endpoint():
    g,p,row,now,end=fixture();req=p.neutral_request
    old=req['observed_at']-(req['source_now_ns']-req['source_stamp_ns'])*1e-9
    assert old<end and end-old==pytest.approx(12e-6,abs=1e-9)
    assert g.accept(p,row,now,13000)=='confirmed'
    e=g.report()['rows'][0]['evidence'];interval=e['source_publication_interval']
    assert end<=interval['lower']<=interval['upper']<p.neutral_first<end+.004
    assert interval['uncertainty_ns']==7861
    assert g.resolve(p,end+.1)=='confirmed'


def test_unchanged_saved_monitor_rejects_the_same_offline_schedule():
    saved=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session502-contact-supervisor001/monitor/stop_monitor.DRAFT.py')
    node=next(n for n in ast.parse(saved.read_text()).body if isinstance(n,ast.ClassDef)and n.name=='FinalSampleChronology')
    scope=dict(deque=deque,copy=copy,math=math,ZERO=ZERO)
    exec(compile(ast.Module(body=[node],type_ignores=[]),str(saved),'exec'),scope)
    g,p,row,now,end=fixture(scope['FinalSampleChronology'])
    assert g.accept(p,row,now,13000)=='pending'
    assert g.resolve(p,end+.004)=='stop'


def test_installed_event_bound_monitor_preserves_other_methods_and_guards():
    saved=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session502-contact-supervisor001/monitor/stop_monitor.DRAFT.py')
    original=saved.read_text();changed=install(original)
    oldtree,newtree=ast.parse(original),ast.parse(changed)
    def outside(tree):
        return [ast.dump(n)for n in tree.body if not(isinstance(n,ast.ClassDef)and n.name=='FinalSampleChronology') and not(isinstance(n,ast.ImportFrom)and any(a.asname=='final_publication_interval'for a in n.names))]
    assert outside(oldtree)==outside(newtree)
    node=next(n for n in newtree.body if isinstance(n,ast.ClassDef)and n.name=='FinalSampleChronology')
    from source_clock_interval import publication_interval,overlaps
    scope=dict(deque=deque,copy=copy,math=math,ZERO=ZERO,final_publication_interval=publication_interval,final_clock_overlaps=overlaps)
    exec(compile(ast.Module(body=[node],type_ignores=[]),'<new event-bound class>','exec'),scope)
    g,p,row,now,end=fixture(scope['FinalSampleChronology'])
    assert g.accept(p,row,now,13000)=='confirmed'
    g,p,row,now,end=fixture(scope['FinalSampleChronology'])
    p.binding.verified=None;p.awaiting_release_binding=lambda at:False
    assert g.accept(p,row,now,13000)=='stop'
    with pytest.raises(ValueError):install(changed)


def test_coverage_uses_selected_phase_boundaries_without_changing_proof():
    path=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session502-contact-supervisor001/c26_base.py')
    from contact_cycle_entry26 import PHASES
    original=path.read_text();changed=align_coverage_phases(original,PHASES)
    def body(s):
        return [ast.dump(n)for n in ast.parse(s).body if not(isinstance(n,ast.Assign)and any(isinstance(t,ast.Name)and t.id in('PHASES','LOAD_PHASES')for t in n.targets))]
    assert body(original)==body(changed)
    for n in ast.parse(changed).body:
        if isinstance(n,ast.Assign)and any(isinstance(t,ast.Name)and t.id in('PHASES','LOAD_PHASES')for t in n.targets):assert ast.literal_eval(n.value)==PHASES
    for phases in((0,26,10),(0,25),(0,float('nan'),26)):
        with pytest.raises(ValueError):align_coverage_phases(original,phases)


@pytest.mark.parametrize('fault',[
    'missing_pair','reversed_pair','wide_pair','clock_after_deadline','clock_after_proof',
    'early_publication','publication_after_zero','future_stamp','stale_stamp',
    'wrong_source','wrong_id','failed_ack','late_ack','ack_before_request',
    'lost_raw','disabled_raw','different_raw','lost_active','lost_zero','late_zero',
    'late_zero_delivery','early_fd','underlying_failure','late_proof',
])
@pytest.mark.parametrize('installed',[False,True])
def test_bad_evidence_still_fails_original_deadline(fault,installed):
    g,p,row,now,end=fixture(installed_class()if installed else FinalSampleChronology);req=p.neutral_request
    if fault=='missing_pair':del req['source_clock_before_ns']
    elif fault=='reversed_pair':req['source_clock_before_ns']=req['source_clock_after_ns']+1
    elif fault=='wide_pair':req['source_clock_after_ns']=req['source_clock_before_ns']+50001
    elif fault in('clock_after_deadline','clock_after_proof'):
        at=end+.0041 if fault=='clock_after_deadline'else now+.0001
        req['source_clock_before_ns']=int(at*1e9);req['source_clock_after_ns']=int(at*1e9)+1000
    elif fault=='early_publication':req['source_stamp_ns']-=100000
    elif fault=='publication_after_zero':
        req['source_clock_before_ns']+=2000000;req['source_clock_after_ns']+=2000000
    elif fault=='future_stamp':req['source_stamp_ns']=req['source_now_ns']+1
    elif fault=='stale_stamp':req['source_stamp_ns']=req['source_now_ns']-20000000
    elif fault=='wrong_source':p.neutral_reply['client_id']='other'
    elif fault=='wrong_id':req['request_id']+=1
    elif fault=='failed_ack':p.neutral_reply['success']=False
    elif fault=='late_ack':p.neutral_reply['observed_at']=end+.0041
    elif fault=='ack_before_request':p.neutral_reply['source_stamp_ns']=req['source_stamp_ns']-1
    elif fault=='lost_raw':g.rx.clear()
    elif fault=='disabled_raw':g.rx[0]['data']='03'+g.rx[0]['data'][2:]
    elif fault=='different_raw':row['torque']+=.01
    elif fault=='lost_active':g.tx.popleft()
    elif fault=='lost_zero':g.tx.pop()
    elif fault=='late_zero':g.tx[-1]['time']=end+.0041;p.neutral_first=end+.0041
    elif fault=='late_zero_delivery':g.tx[-1]['observed']=end+.0041
    elif fault=='early_fd':g.tx.insert(1,dict(time=end-.0001,observed=now,data='fffffffffffffffd'))
    elif fault=='underlying_failure':p.failure='source guard'
    elif fault=='late_proof':now=end+.0041
    assert g.accept(p,row,now,13000)!='confirmed'
    assert g.resolve(p,end+.0041)=='stop'
