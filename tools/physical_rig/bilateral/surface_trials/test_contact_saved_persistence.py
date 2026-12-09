import copy
import unittest
from dataclasses import replace

import contact_release_witness as base
from contact_release_persistence import derive_witness
from contact_saved_event import moving_event as original_event
from contact_saved_persistence import derive
from test_contact_release_persistence import stream

_, Binding = derive_witness(base)
moving_event = derive(original_event)


def fixture():
    parent = Binding(0., 'lower'); packets = []
    for p in stream():
        packets.append(p); event = parent.witness.observe(p)
        if event is not None: break
    parent.propose(event, event['host_time'])
    monitor = Binding(0., 'lower')
    for p in packets: monitor.witness.observe(replace(p, arrival_time=p.arrival_time+.001))
    monitor.propose(event, event['host_time']+.001)
    p = dict(start=0., moving_release_event=event, moving_release_dispatched=event['host_time']+.0001,
        c26=dict(protocol='contact_moving_unload_v1', failure=None, plan_started=0., release_binding=parent.report()))
    m = dict(C26=dict(protocol='contact_moving_unload_v1', failure=None, plan_started=0., release_binding=monitor.report()))
    producer = dict(started=0., planned_duration=26., release_protocol='contact_moving_unload_v1',
        release_trigger=event['host_time'], release_received=event['host_time']+.0002,
        ended=event['host_time']+.0003, success=True, reason='moving_release')
    feedback = {axis: [] for axis in (1,2,3)}
    for row in packets:
        feedback[row.axis].append(dict(feedback_count=row.sequence, receive_time=row.receive_time,
            host_time=row.arrival_time+.020, position=row.position, absolute_position_valid=True,
            target_active=True, _raw={'fixture_annotation': 'Raw match is an earlier audit layer'}, _status=1))
    events = [dict(type='C_MOVING_RELEASE_DISPATCH', time=event['host_time']+.0002, witness=event)]
    return [p,m,producer,feedback,events,'lower']


class SavedPersistenceTests(unittest.TestCase):
    def test_exact_raw_long_intervals_with_late_recorder(self):
        v=fixture();before=copy.deepcopy(v);r=moving_event(*v)
        self.assertEqual(v,before)
        self.assertEqual(r['raw_motion_persistence'],v[0]['c26']['release_binding']['verified']['motion_persistence'])

    def test_missing_old_packet_outside_original20ms(self):
        v=fixture();v[3][2].pop(5)
        original_event(*v)
        with self.assertRaisesRegex(ValueError,'noncontiguous'):moving_event(*v)

    def test_missing_entire_old_history(self):
        v=fixture();stamp=v[0]['moving_release_event']['host_time']
        v[3][1]=[r for r in v[3][1] if r['receive_time'] >= stamp-.030]
        original_event(*v)
        with self.assertRaisesRegex(ValueError,'missing100ms'):moving_event(*v)

    def test_old_packet_inactive_or_unmatched(self):
        for field,value in [('_status',0),('target_active',False),('absolute_position_valid',False)]:
            v=fixture();v[3][2][5][field]=value
            original_event(*v)
            with self.assertRaisesRegex(ValueError,'inactive'):moving_event(*v)

    def test_old_endpoint_can_not_fake_progress(self):
        v=fixture();v[3][1][0]['position']=v[3][1][-1]['position']
        original_event(*v)
        with self.assertRaisesRegex(ValueError,'two inward'):moving_event(*v)

    def test_both_observer_long_proofs_required(self):
        for proof in ('parent','monitor'):
            v=fixture();p=v[0]['c26'] if proof=='parent' else v[1]['C26']
            p['release_binding']['verified']['motion_persistence']['2']['first_sequence']+=1
            with self.assertRaisesRegex(ValueError,proof+'100ms'):moving_event(*v)


if __name__ == '__main__': unittest.main()
