import copy
import unittest
from ab_saved_recording_barrier import audit_recording_barrier


def fixture():
    feedback=[];states=[];claims={};actions={}
    for a in (1,2,3):
        lane=[dict(axis=a,feedback_count=i+1,receive_time=100+i*.002,host_time=100+i*.002+.0001,
                   target_active=False,absolute_position_valid=True)for i in range(103)]
        feedback.extend(lane);states.append(dict(axis=a,host_time=100.2042,phase=0,status=0,target_active=False))
        claims[str(a)]=dict(first_count=1,last_count=103,count=103,first_acquired=100.,last_acquired=100.204)
        actions[a]=[dict(_kind='FC',_time=100.213)]
    ack=dict(type='ARM_RECORDING_QUALIFIED',whole_recording_continuous=True,request_sent=100.202,
             qualified_at=100.205,axes=claims)
    recorder=dict(arm_recording_qualification=ack,arm_recording_rejection=None)
    events=[dict(type='ARM_RECORDING_QUALIFIED',acknowledgement=copy.deepcopy(ack),time=100.206),
            dict(type='START_DISPATCH',sent_time=100.212,time=100.2121)]
    return [events,recorder,feedback,states,actions]


class SavedBarrierTests(unittest.TestCase):
    def test_exact_saved_messages_match_receipt(self):
        self.assertTrue(audit_recording_barrier(*fixture())['qualified'])

    def test_missing_or_replayed_early_sample_cannot_hide_behind_fresh_end(self):
        for replay in (False,True):
            values=fixture()
            if replay:values[2][4]=copy.deepcopy(values[2][3])
            else:values[2].pop(4)
            with self.assertRaises(ValueError):audit_recording_barrier(*values)

    def test_early_enable_stale_ack_and_duplicate_start_fail(self):
        for mutate in [lambda v:v[4][1][0].update(_time=100.201),
                       lambda v:v[0][1].update(sent_time=100.226,time=100.2261),
                       lambda v:v[0].append(copy.deepcopy(v[0][1]))]:
            values=fixture();mutate(values)
            with self.assertRaises(ValueError):audit_recording_barrier(*values)

    def test_active_state_missing_axis_rejection_and_changed_receipt_fail(self):
        for mutate in [lambda v:v[3][0].update(phase=2,status=1),
                       lambda v:v[1]['arm_recording_qualification']['axes'].pop('3'),
                       lambda v:v[1].update(arm_recording_rejection={'reason':'gap'}),
                       lambda v:v[0][0]['acknowledgement']['axes']['1'].update(count=104)]:
            values=fixture();mutate(values)
            with self.assertRaises(ValueError):audit_recording_barrier(*values)


if __name__=='__main__':unittest.main()
