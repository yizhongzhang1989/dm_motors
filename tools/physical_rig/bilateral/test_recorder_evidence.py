"""Pure evidence accounting; no ROS initialization or hardware transport."""
from record_only import Evidence, file_record


def feedback(axis, count, received):
    return dict(axis=axis, host_time=received + .001, feedback_count=count,
                receive_time=received, absolute_position_valid=True)


def healthy():
    evidence = Evidence()
    for axis in (1, 2, 3):
        evidence.record('feedback', feedback(axis, 100, 1.))
        evidence.record('feedback', feedback(axis, 101, 1.002))
        evidence.record('state', dict(axis=axis, host_time=1., phase=2, motor_id=axis,
                        mode=1, direction=1., software_offset=0., pmax=12.5, vmax=50., tmax=10.,
                        feedback_count=100, rejected_commands=2))
    return evidence


def test_continuous_coverage_and_sparse_state_snapshots_are_distinct():
    evidence = healthy()
    assert evidence.quality() == []
    record = evidence.feedback['1']['counter']['feedback_count']
    assert record['count'] == 2 and record['first'] == 100 and record['last'] == 101
    assert record['missing'] == record['backwards'] == record['duplicates'] == 0
    evidence.record('state', dict(axis=1, host_time=1.1, phase=2, motor_id=1,
                    mode=1, direction=1., software_offset=0., pmax=12.5, vmax=50., tmax=10.,
                    feedback_count=150, rejected_commands=3))
    assert evidence.quality() == []  # State snapshots need not contain every raw sample.
    assert evidence.states['1']['counters']['rejected_commands']['maximum'] == 3


def test_feedback_drop_replay_and_reset_are_reported_without_commands():
    evidence = healthy()
    for count, timestamp in ((105, 1.01), (105, 1.012), (1, 1.009)):
        evidence.record('feedback', feedback(2, count, timestamp))
    record = evidence.feedback['2']['counter']['feedback_count']
    assert (record['missing'], record['duplicates'], record['backwards']) == (3, 1, 1)
    assert len(evidence.quality()) == 2


def test_producer_sequences_are_scoped_by_axis_and_source_not_topic():
    evidence = healthy()
    for source, topic, sequence in [('one', 'target', 1), ('two', 'setpoint', 90),
                                    ('one', 'setpoint', 2), ('two', 'setpoint', 92)]:
        evidence.record('targets', dict(axis=3, host_time=2., client_id=source,
                                       topic='/motor_3/' + topic, sequence=sequence))
    assert evidence.sources['3:one']['sequence']['producer']['missing'] == 0
    assert set(evidence.sources['3:one']['topics']) == {'/motor_3/target', '/motor_3/setpoint'}
    assert evidence.sources['3:two']['sequence']['producer']['missing'] == 1
    assert evidence.quality() == ['3:two: observed target sequence gaps/replay/reset']


def test_wire_observer_loss_and_clock_range_are_explicit():
    evidence = healthy()
    for dropped, source_time, uncertainty in ((7, 1., .000001), (9, 2., .000003)):
        evidence.record('bus', dict(host_time=source_time, observer_dropped=dropped,
                        source_time=source_time, source_time_uncertainty=uncertainty))
    assert evidence.bus_counters['observer_dropped']['first'] == 7
    assert evidence.bus_counters['observer_dropped']['last'] == 9
    assert any('CAN observer dropped' in issue for issue in evidence.quality())
    assert evidence.clocks['bus:all::source_time_uncertainty']['maximum'] == .000003


def test_raw_files_are_hashed_after_close(tmp_path):
    path = tmp_path / 'evidence.jsonl'
    path.write_bytes(b'abc')
    assert file_record(path) == {'size': 3, 'sha256': 'ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad'}
