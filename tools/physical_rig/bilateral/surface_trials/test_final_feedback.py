"""Regression for the two queued C samples observed in K20 trial 201."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

from final_feedback import accept_pending_final_feedback, passive_observers_ready

ROOT = Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop')
spec = importlib.util.spec_from_file_location('existing_final_time_guard',
    ROOT/'resume-20261118-contact/pending_mixed_clock.py')
guard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(guard)


def proof():
    return SimpleNamespace(failure=None,plan_started=100.,sources={3:'driver'},
                           neutral_request=None,neutral_reply=None)


def test_two_samples_preserve_original_deadline():
    p = proof()
    first, second = 125.998744531, 125.999686988
    assert accept_pending_final_feedback(None,0,first)
    assert guard.awaiting_final_witness(p,first,126.001)
    assert accept_pending_final_feedback(first,1,second)
    assert guard.awaiting_final_witness(p,second,126.0013)
    assert not guard.awaiting_final_witness(p,first,126.004)


def test_third_duplicate_regression_and_inconsistent_state_rejected():
    assert not accept_pending_final_feedback(125.999,2,125.9995)
    assert not accept_pending_final_feedback(125.999,1,125.999)
    assert not accept_pending_final_feedback(125.999,1,125.998)
    assert not accept_pending_final_feedback(None,1,125.999)


def test_early_missing_source_and_failed_ack_remain_rejected():
    p = proof()
    assert not guard.awaiting_final_witness(p,125.9979,126.001)
    assert not guard.awaiting_final_witness(p,125.999,125.9999)
    assert not guard.awaiting_final_witness(p,126.0,126.001)
    p.neutral_request = dict(client_id='wrong',kind=2,operation=10,
                            request_id=1<<62,valid_for=.05,observed_at=126.)
    assert not guard.awaiting_final_witness(p,125.999,126.001)
    p.neutral_request = None
    p.neutral_reply = dict(client_id='driver',kind=2,request_id=1<<62,
                          success=False,observed_at=126.)
    assert not guard.awaiting_final_witness(p,125.999,126.001)


def test_passive_tx_discovery_must_precede_ready():
    rx = SimpleNamespace(sequence=50,latest=10.)
    tx = SimpleNamespace(sequence=0,latest=None)
    assert not passive_observers_ready(rx,tx,10.001)
    tx.sequence,tx.latest = 1,10.001
    assert passive_observers_ready(rx,tx,10.002)
    assert not passive_observers_ready(rx,tx,10.03)
    assert not passive_observers_ready(rx,tx,9.999)
