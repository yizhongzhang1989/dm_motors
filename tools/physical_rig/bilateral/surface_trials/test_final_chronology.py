"""Saved 308 regression and hostile chronology variants; no ROS/motor I/O."""
import copy
import json
from pathlib import Path
from types import SimpleNamespace

import pytest
from final_chronology import FinalSampleChronology

ROOT=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop')
TRIAL=ROOT/'hardware/AB-shelfK500-contact26-308'


def fixture(timely_delivery=True):
    diagnostic=json.loads((ROOT/'resume-20261118-contact/session3-boundary308.json').read_text())
    cfg=json.loads((TRIAL/'config.json').read_text())
    mc=json.loads(Path(cfg['monitor_config']['path']).read_text())
    # Identity keys are also present in the independent parent stop proof.
    parent=json.loads((TRIAL/'result.json').read_text())
    mon=json.loads((TRIAL/'monitor-result.json').read_text())
    end=diagnostic['end'];c=mon['C26'];row=next(r for r in diagnostic['nearby_feedback'] if r['feedback_count']==diagnostic['reason']['feedback_count'])
    identity=dict(master_id=0,direction=1.,pmax=12.5,vmax=50.,tmax=10.)
    guard=FinalSampleChronology(identity)
    proof=SimpleNamespace(failure=None,plan_started=end-26,sources={3:cfg['c_source']},neutral_request=c['neutral_request'],neutral_reply=c['neutral_reply'],neutral_first=c['first_raw_zero'])
    # AB308 predates paired clocks. These are explicit synthetic clock samples
    # for policy tests, not recovered historical arrival/clock evidence.
    req=proof.neutral_request
    paired=int(req['observed_at']*1e9)
    req.update(source_clock_before_ns=paired,source_clock_after_ns=paired)
    for r in map(json.loads,(TRIAL/'data/wire.jsonl').open()):
        stamp=r['received_steady']*1e-9
        if end-.025<=stamp<=end+.004:
            frame=dict(r,data=list(bytes.fromhex(r['data_hex'])))
            # Saved wire content/acquisition timestamps; inject a known 1ms delivery
            # for the positive policy case. Recorder delivery was ~29ms late
            # and is separately tested as inadmissible. This does not requalify308.
            observed=stamp+.001 if timely_delivery else r['host_ns']*1e-9
            (guard.record_rx if r['kind']=='RX' else guard.record_tx)(frame,observed)
    return guard,proof,row,end


def test_saved_packet_content_with_timely_delivery_preserves_acquisition_time():
    guard,p,row,end=fixture()
    assert end-row['receive_time']>.0025
    assert guard.accept(p,row,end+.0039,13000)=='confirmed'
    evidence=guard.report()['rows'][0]['evidence']
    assert evidence['raw']['time']==row['receive_time']
    assert evidence['active_tx']['time']<=row['receive_time']<end<=evidence['first_zero']['time']
    assert guard.resolve(p,end+1)=='confirmed'


@pytest.mark.parametrize('fault', ['wrong_source','failed_ack','late_ack','early_request','late_wire_observation','raw_mismatch','disabled_raw','early_zero','early_fd','lost_raw','stale_sample','source_failed'])
def test_invalid_or_late_evidence_does_not_inherit_the_valid_case(fault):
    g,p,r,end=fixture()
    if fault=='wrong_source':p.neutral_reply['client_id']='not-selected'
    elif fault=='failed_ack':p.neutral_reply['success']=False
    elif fault=='late_ack':p.neutral_reply['observed_at']=end+.0041
    elif fault=='early_request':p.neutral_request['observed_at']=end-.0001
    elif fault=='late_wire_observation':
        next(t for t in g.tx if t['data']=='7fff7ff0000007ff')['observed']=end+.0041
    elif fault=='raw_mismatch':r['native_position']+=.001
    elif fault=='disabled_raw':
        x=next(x for x in g.rx if x['time']==r['receive_time']);x['data']='03'+x['data'][2:]
    elif fault in ('early_zero','early_fd'):
        entry=dict(time=end-.0002,observed=end+.0001,data='7fff7ff0000007ff'if fault=='early_zero'else'fffffffffffffffd')
        g.tx=type(g.tx)(sorted([*g.tx,entry],key=lambda x:x['time']),maxlen=256)
    elif fault=='lost_raw':g.rx.clear()
    elif fault=='stale_sample':r['receive_time']=end-.021
    elif fault=='source_failed':p.failure='selected plan envelope failed'
    assert g.accept(p,r,end+.0039,13000)!='confirmed'
    assert g.resolve(p,end+.0041)=='stop'


def test_pending_proof_never_extends_deadline_or_resurrects_failure():
    g,p,r,end=fixture();saved=p.neutral_reply;p.neutral_reply=None
    assert g.accept(p,r,end+.0018,13000)=='pending'
    assert g.resolve(p,end+.004)=='stop'
    p.neutral_reply=saved
    assert g.resolve(p,end+.0042)=='stop'


def test_consecutive_count_limit_and_no_admission_before_end():
    g,p,r,end=fixture()
    assert g.accept(p,r,end-.0001,13000)=='stop'
    for variant in ('duplicate','third'):
        g,p,r,end=fixture();assert g.accept(p,r,end+.0039,13000)=='confirmed'
        if variant=='duplicate':assert g.accept(p,r,end+.0039,13000)=='stop'
        else:
            # Artificial pending second sample cannot cause a third admission.
            q=copy.deepcopy(r);q['feedback_count']+=1;q['receive_time']+=.0001
            assert g.accept(p,q,end+.0039,13000)=='pending'
            q['feedback_count']+=1;q['receive_time']+=.0001
            assert g.accept(p,q,end+.0039,13000)=='stop'


def test_actual_recorder_delivery_does_not_prove_online_timeliness():
    g,p,r,end=fixture(timely_delivery=False)
    assert g.accept(p,r,end+.0039,13000)=='pending'
    assert g.resolve(p,end+.0041)=='stop'
