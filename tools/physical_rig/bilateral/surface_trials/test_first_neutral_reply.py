import copy
import pytest
from first_neutral_reply import FirstNeutralReply


def reply(**changes):
    row = dict(client_id='selected', request_id=1 << 62, kind=2, success=True,
               operation_ids=[], operation_id=0, state=0, address=0, raw_value=0,
               ready=False, message='ACK', target_sequence=0, source_stamp_ns=12345)
    row.update(changes)
    return row


def test_earliest_receipt_survives_late_identical_delivery():
    gate = FirstNeutralReply('selected')
    row = reply(source_now_ns=12400)
    assert gate.accept(row, 26.001)
    row['source_now_ns'] = 99999
    assert not gate.accept(row, 26.030)
    assert gate.first['observed_at'] == 26.001 and gate.duplicates == 1


@pytest.mark.parametrize('change', [dict(success=False), dict(source_stamp_ns=54321),
                                    dict(message='different'), dict(operation_ids=[7])])
def test_conflicting_second_delivery_is_rejected(change):
    gate = FirstNeutralReply('selected')
    assert gate.accept(reply(), 1.)
    with pytest.raises(ValueError):
        gate.accept(reply(**change), 1.001)


@pytest.mark.parametrize('change', [dict(client_id='other'), dict(kind=11), dict(request_id=7)])
def test_unselected_reliable_messages_are_unchanged(change):
    gate = FirstNeutralReply('selected')
    assert gate.accept(reply(**change), 1.) and gate.first is None


def test_failed_or_late_first_ack_is_not_promoted():
    gate = FirstNeutralReply('selected')
    assert gate.accept(reply(success=False), 26.030)
    assert gate.first['observed_at'] == 26.030 and gate.first['payload']['success'] is False


def test_copied_evidence_and_regression():
    gate = FirstNeutralReply('selected')
    row = reply()
    assert gate.accept(row, 1.)
    before = gate.report()
    row['operation_ids'].append(1)
    assert gate.report() == before
    before['first']['payload']['operation_ids'].append(2)
    assert gate.first['payload']['operation_ids'] == []
    with pytest.raises(ValueError):
        gate.accept(reply(), .9)


def test_install_keeps_original_proof_and_reliable_reader():
    from pathlib import Path
    import ast
    from neutral_reply_source import install
    parent = Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/'
                  'shelf-bound-K500-332/monitor/stop_monitor.DRAFT.py').read_text()
    changed = install(parent)
    ast.parse(changed)
    assert changed.count("'/motor_3/control_result'") == 1  # Additional fixed C endpoint.
    assert "else reliable(256)" in changed  # Original per-axis reader remains.
    for name in ('FinalSampleChronology', 'Monitor'):
        old = next(n for n in ast.parse(parent).body if isinstance(n, ast.ClassDef) and n.name == name)
        new = next(n for n in ast.parse(changed).body if isinstance(n, ast.ClassDef) and n.name == name)
        if name == 'FinalSampleChronology':
            assert ast.dump(old) == ast.dump(new)
        else:
            for method in ('feedback', 'tick', 'stop', 'native_observation'):
                assert ast.dump(next(n for n in old.body if getattr(n, 'name', None) == method)) == \
                       ast.dump(next(n for n in new.body if getattr(n, 'name', None) == method))
