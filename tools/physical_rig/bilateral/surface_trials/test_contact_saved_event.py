"""Synthetic proof/raw annotations exercise only the saved event audit layer."""
import copy
from dataclasses import replace
import unittest

import contact_release_witness as base
from contact_release_margin import derive_witness
from contact_saved_event import moving_event
from test_contact_release_margin import packets

_,Binding=derive_witness(base)


def fixture():
    parent_binding=Binding(0.,'lower');selected=[];event=None
    for packet in packets():
        selected.append(packet);event=parent_binding.witness.observe(packet)
        if event is not None:break
    parent_binding.propose(event,event['host_time'])
    monitor_binding=Binding(0.,'lower')
    for packet in selected:monitor_binding.witness.observe(replace(packet,arrival_time=packet.arrival_time+.001))
    monitor_binding.propose(event,event['host_time']+.001)
    parent=dict(start=0.,moving_release_event=copy.deepcopy(event),moving_release_dispatched=event['host_time']+.0001,
        c26=dict(protocol='contact_moving_unload_v1',failure=None,plan_started=0.,release_binding=parent_binding.report()))
    monitor=dict(C26=dict(protocol='contact_moving_unload_v1',failure=None,plan_started=0.,release_binding=monitor_binding.report()))
    producer=dict(started=0.,planned_duration=26.,release_protocol='contact_moving_unload_v1',
        release_trigger=event['host_time'],release_received=event['host_time']+.0002,
        ended=event['host_time']+.0003,success=True,reason='moving_release')
    feedback={axis:[] for axis in (1,2,3)}
    for p in selected:
        feedback[p.axis].append(dict(feedback_count=p.sequence,receive_time=p.receive_time,
            host_time=p.arrival_time+.010,position=p.position,absolute_position_valid=True,target_active=True,
            _raw={'test_annotation':'Raw codec matching is a separately tested preceding layer'},_status=1))
    events=[dict(type='C_MOVING_RELEASE_DISPATCH',time=event['host_time']+.0002,witness=copy.deepcopy(event))]
    return [parent,monitor,producer,feedback,events,'lower']


class SavedEventTests(unittest.TestCase):
    def test_join_uses_own_observers_even_when_recorder_is_late(self):
        values=fixture();before=copy.deepcopy(values);result=moving_event(*values)
        self.assertEqual(values,before)
        self.assertGreater(result['observers']['monitor']['last_arrivals']['1'],
                           result['observers']['parent']['last_arrivals']['1'])
        for pair in result['interior_motion_pairs'].values():
            self.assertGreater(pair['first_receive_time'],result['end']+.004-.020)
            self.assertLess(pair['last_receive_time'],result['end'])

    def test_raw_interval_missing(self):
        v=fixture();v[3][1].pop(3)
        with self.assertRaisesRegex(ValueError,'absent'):moving_event(*v)

    def test_raw_interval_disabled(self):
        v=fixture();v[3][1][3]['_status']=0
        with self.assertRaisesRegex(ValueError,'inactive'):moving_event(*v)

    def test_recorded_movement_altered(self):
        v=fixture();v[3][1][-1]['position']+=.001
        with self.assertRaisesRegex(ValueError,'movement'):moving_event(*v)

    def test_parent_arrival_must_match_its_event(self):
        v=fixture();p=v[0]['c26']['release_binding'];p['verified']['packets']['1']['independent_last_arrival']-=.00001
        with self.assertRaisesRegex(ValueError,'Parent packet arrival'):moving_event(*v)

    def test_monitor_cannot_claim_a_different_interior_pair(self):
        v=fixture();v[1]['C26']['release_binding']['verified']['motion_margin']['1']['first_sequence']+=1
        with self.assertRaisesRegex(ValueError,'interior packet'):moving_event(*v)

    def test_monitor_binding_after_deadline(self):
        v=fixture();v[1]['C26']['release_binding']['verified']['verified_at']=v[0]['moving_release_event']['host_time']+.0041
        with self.assertRaisesRegex(ValueError,'outside4ms'):moving_event(*v)

    def test_producer_ended_late(self):
        v=fixture();v[2]['ended']=v[0]['moving_release_event']['host_time']+.0041
        with self.assertRaisesRegex(ValueError,'outside4ms'):moving_event(*v)

    def test_prior_near_face_missing(self):
        v=fixture();v[3][2][0]['position']+=.01
        with self.assertRaisesRegex(ValueError,'near-face'):moving_event(*v)

    def test_repeated_dispatch_rejected(self):
        v=fixture();v[4].append(copy.deepcopy(v[4][0]))
        with self.assertRaisesRegex(ValueError,'repeated'):moving_event(*v)


if __name__=='__main__':unittest.main()
