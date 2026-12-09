"""Synthetic raw annotations test this audit layer, not actual CAN matching."""
import copy
from dataclasses import replace
import unittest

from unloaded_moving_release import ReleaseBinding, POSITION_BIN
from test_unloaded_moving_release import selected, packets
from saved_unloaded_moving_release import endpoint, moving_event, actual_pre_zero_motion


def fixture():
    rows,event=selected()
    end=event['host_time']
    proofs=[]
    for delay in (0.,.001):
        b=ReleaseBinding(100.)
        for p in rows:b.witness.observe(replace(p,arrival_time=p.arrival_time+delay))
        b.propose(event,end+delay)
        b.transition(end+.002)
        proofs.append(dict(protocol='motion_triggered_unloaded26_v1',failure=None,
            plan_started=100.,release_binding=b.report()))
    parent=dict(execution_complete=True,start=100.,moving_release_event=event,
        moving_release_dispatched=end+.0002,c26=proofs[0])
    monitor=dict(success=True,C26=proofs[1])
    producer=dict(started=100.,release_trigger=end,release_received=end+.0003,
        ended=end+.0004,success=True,planned_duration=26.,
        release_protocol='motion_triggered_unloaded26_v1',reason='moving_release')
    lanes={axis:[] for axis in (1,2,3)}
    for p in rows:
        lanes[p.axis].append(dict(feedback_count=p.sequence,receive_time=p.receive_time,
            host_time=p.arrival_time+.1,position=p.position,absolute_position_valid=True,target_active=True,
            _status=1,_raw={'synthetic_annotation':True}))
    events=[dict(type='C_MOVING_RELEASE_DISPATCH',time=end+.0002,witness=copy.deepcopy(event))]
    return [parent,monitor,producer,lanes,events]


class SavedMotionTest(unittest.TestCase):
    def test_independent_observers_and_late_recorder(self):
        args=fixture();before=copy.deepcopy(args)
        result=moving_event(*args)
        self.assertTrue(result['motion_witness'])
        self.assertEqual(args,before)
        self.assertTrue(actual_pre_zero_motion(args[3],args[2]['release_trigger']+.001)['passed'])

    def test_invalid_saved_claims(self):
        for case in ('failed_parent','failed_monitor','late_source','late_dispatch','repeat_dispatch',
                     'wrong_protocol','wrong_start','late_binding','wrong_count','wrong_position',
                     'missing_raw','inactive','gap','duplicate','outside_window','wrong_parent_arrival',
                     'different_observer_interval','false_moving_flag','extra_window','extra_axis'):
            with self.subTest(case=case):
                args=fixture();p,m,s,f,events=args
                event=p['moving_release_event'];end=s['release_trigger']
                v=m['C26']['release_binding']['verified']
                w=event['axes']['2']['windows']['0.1']
                first=next(r for r in f[2] if r['feedback_count']==w['first_feedback_count'])
                if case=='failed_parent':p['execution_complete']=False
                elif case=='failed_monitor':m['success']=False
                elif case=='late_source':s['ended']=end+.0041
                elif case=='late_dispatch':p['moving_release_dispatched']=end+.0041
                elif case=='repeat_dispatch':events.append(copy.deepcopy(events[0]))
                elif case=='wrong_protocol':s['release_protocol']='unloaded_fixed26_v1'
                elif case=='wrong_start':s['started']+=.001
                elif case=='late_binding':v['verified_at']=end+.0041
                elif case=='wrong_count':w['samples']-=1
                elif case=='wrong_position':f[2][-1]['position']+=.01
                elif case=='missing_raw':del first['_raw']
                elif case=='inactive':first['target_active']=False
                elif case=='gap':f[2].remove(first)
                elif case=='duplicate':f[2].append(copy.deepcopy(first))
                elif case=='outside_window':first['receive_time']=end-.101
                elif case=='wrong_parent_arrival':p['c26']['release_binding']['verified']['packets']['2']['0.1']['independent_last_arrival']+=.0001
                elif case=='different_observer_interval':v['packets']['2']['0.1']['first_sequence']+=1
                elif case=='false_moving_flag':v['motion_witness']=False
                elif case=='extra_window':v['packets']['2']['1.0']={}
                elif case=='extra_axis':v['packets']['4']={}
                with self.assertRaises(ValueError):moving_event(*args)

    def test_fallback_cannot_claim_motion(self):
        args=fixture();p,m,s,_,_=args
        p.pop('moving_release_event');p.pop('moving_release_dispatched')
        s.update(release_trigger=126.,release_received=126.0002,ended=126.0003,reason='no_motion_before_fixed_end')
        for proof in (p['c26'],m['C26']):
            b=ReleaseBinding(100.);b.transition(126.0001);proof['release_binding']=b.report()
        self.assertFalse(endpoint(p,m,s)['motion_witness'])
        with self.assertRaisesRegex(ValueError,'fallback'):moving_event(*args)
        m['C26']['release_binding']['verified']['motion_witness']=True
        with self.assertRaises(ValueError):endpoint(p,m,s)

    def test_actual_zero_shift_can_remove_event_window_movement(self):
        lanes={a:[] for a in (1,2,3)}
        end=123.5001
        for p in packets(stop_at=123.506):
            # One additional bin occurs within the event's20ms window, but
            # before the20ms window of a zero sent4ms later.
            bins=0 if p.receive_time<123.42 else 3 if p.receive_time<123.4821 else 4
            lanes[p.axis].append(dict(feedback_count=p.sequence,receive_time=p.receive_time,
                position=bins*POSITION_BIN*(1 if p.axis==3 else -1),
                absolute_position_valid=True,target_active=True,_status=1,_raw={}))
        self.assertTrue(actual_pre_zero_motion(lanes,end)['passed'])
        self.assertFalse(actual_pre_zero_motion(lanes,end+.004)['passed'])

    def test_missing_or_inactive_actual_zero_data_rejected(self):
        args=fixture();end=args[2]['release_trigger']+.001
        for case in ('missing','inactive','unmatched'):
            lanes=copy.deepcopy(args[3])
            if case=='missing':lanes[2]=[]
            elif case=='inactive':lanes[2][-1]['target_active']=False
            else:del lanes[2][-1]['_raw']
            with self.assertRaises(ValueError):actual_pre_zero_motion(lanes,end)


if __name__=='__main__':
    unittest.main()
