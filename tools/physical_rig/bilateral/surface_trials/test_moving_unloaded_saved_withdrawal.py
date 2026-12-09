"""Saved operation/wire tampering; synthetic independently timed observers."""
import copy
import unittest

from moving_unloaded_saved_withdrawal import moving_unloaded_zero_and_fd as moving_zero_and_fd, ZERO
from test_saved_unloaded_moving_release import fixture as event_fixture


def fixture():
    parent,monitor,producer,feedback,events=event_fixture()
    parent['producer_summary']=producer
    end=parent['moving_release_event']['host_time'];zero=end+.001;fence=zero+.101;fd=fence+.001
    source=parent['c_source']='identify_saved_test'
    controls=[];replies=[]
    for label,proof in (('parent',parent['c26']),('monitor',monitor['C26'])):
        delay=0 if label=='parent' else .0005
        request=dict(client_id=source,kind=2,request_id=1<<62,operation=10,valid_for=.05,
            source_stamp_ns=200_000_000_000,source_now_ns=200_000_000_000+round((.0003+delay)*1e9),
            observed_at=end+.0005+delay)
        reply=dict(client_id=source,kind=2,request_id=1<<62,success=True,source_stamp_ns=200_000_100_000,
            observed_at=end+.0007+delay)
        fdreq=dict(client_id=source,kind=2,request_id=17,operation=2,valid_for=.5,
            source_stamp_ns=200_103_000_000,observed_at=fence+.0001+delay)
        fdreply=dict(client_id=source,kind=2,request_id=17,success=True,
            source_stamp_ns=200_103_100_000,observed_at=fence+.0003+delay)
        confirmed=end+.0013+delay
        proof.update(first_raw_zero=zero,fd_wire=fd,fd_fence=fence,neutral_request=request,neutral_reply=reply,
            fd_request=fdreq,fd_reply=fdreply,
            withdrawal_confirmed=dict(event_time=end,confirmed_at=confirmed,
                independent_endpoint=copy.deepcopy(proof['release_binding']['verified']),
                source_publication=request['observed_at']-(request['source_now_ns']-request['source_stamp_ns'])*1e-9,
                first_zero=dict(time=zero,observed_at=end+.0012+delay,data_hex='7fff7ff0000007ff'),
                request_seen=request['observed_at'],reply_seen=reply['observed_at']))
        if label=='parent':
            for r in (request,fdreq):controls.append(dict(copy.deepcopy(r),axis=3,host_time=end+.030))
            for r in (reply,fdreply):replies.append(dict(copy.deepcopy(r),axis=3,host_time=end+.030))
    parent['C_FD_submission']=dict(fence=fence,submitted=fence+.00001,returned=fd+.0001)
    actions={3:[dict(_kind='FC',_time=99.999),dict(_kind='MIT',_time=end-.002,_codes=(4,5,6,7,8)),
        dict(_kind='MIT',_time=zero,_codes=ZERO),dict(_kind='MIT',_time=zero+.002,_codes=ZERO),
        dict(_kind='FD',_time=fd)]}
    states=[dict(axis=3,phase=2,status=1,output_inhibited=True,error='Source requested neutral output',
        active_source='',target_active=False,host_time=end+.003)]
    events.extend([dict(type='C_GO_DISPATCH'),dict(type='C_FD_DISPATCH')])
    evidence=dict(source_request=end+.0002,source_request_id=1<<62)
    return [parent,monitor,actions,states,controls,replies,events,100.,None,evidence]


class SavedWithdrawalTests(unittest.TestCase):
    def test_own_arrivals_join_same_capture(self):
        v=fixture();before=copy.deepcopy(v);r=moving_zero_and_fd(*v)
        self.assertEqual(v,before)
        self.assertLess(r['observers']['parent']['zero_observed_at'],r['observers']['monitor']['zero_observed_at'])
        self.assertGreaterEqual(r['raw_zero_hold_s'],.100)

    def test_premature_zero_cannot_be_skipped(self):
        v=fixture();v[2][3].insert(1,dict(_kind='MIT',_time=101.,_codes=ZERO))
        with self.assertRaisesRegex(ValueError,'First post-GO'):moving_zero_and_fd(*v)

    def test_zero_observer_after_deadline(self):
        v=fixture();v[1]['C26']['withdrawal_confirmed']['first_zero']['observed_at']+=.005
        with self.assertRaisesRegex(ValueError,'observation'):moving_zero_and_fd(*v)

    def test_neutral_ack_late_even_with_earlier_recorder(self):
        v=fixture();v[1]['C26']['neutral_reply']['observed_at']+=.005
        with self.assertRaisesRegex(ValueError,'neutral/ACK'):moving_zero_and_fd(*v)

    def test_ack_header_changed(self):
        v=fixture();v[5][0]['source_stamp_ns']+=1
        with self.assertRaisesRegex(ValueError,'absent'):moving_zero_and_fd(*v)

    def test_short_actual_zero_hold(self):
        v=fixture();v[2][3][-1]['_time']-=.003
        with self.assertRaisesRegex(ValueError,'zero100ms'):moving_zero_and_fd(*v)

    def test_nonzero_returns_after_first_zero(self):
        v=fixture();v[2][3][-2]['_codes']=(32767,2047,0,0,2048)
        with self.assertRaisesRegex(ValueError,'Nonzero'):moving_zero_and_fd(*v)

    def test_fd_reply_late(self):
        v=fixture();v[1]['C26']['fd_reply']['observed_at']+=.051
        with self.assertRaisesRegex(ValueError,'fence50ms'):moving_zero_and_fd(*v)

    def test_raw_fd_after_event_deadline(self):
        v=fixture();v[2][3][-1]['_time']=v[0]['moving_release_event']['host_time']+.191
        with self.assertRaisesRegex(ValueError,'FD190ms'):moving_zero_and_fd(*v)

    def test_source_publication_laundering(self):
        v=fixture();v[1]['C26']['withdrawal_confirmed']['source_publication']-=.002
        with self.assertRaisesRegex(ValueError,'publication'):moving_zero_and_fd(*v)

    def test_different_motion_binding(self):
        v=fixture();v[1]['C26']['withdrawal_confirmed']['independent_endpoint']['event']['host_time']+=.001
        with self.assertRaisesRegex(ValueError,'same independent'):moving_zero_and_fd(*v)

    def test_state_retirement_missing(self):
        v=fixture();v[3].clear()
        with self.assertRaisesRegex(ValueError,'retirement'):moving_zero_and_fd(*v)


if __name__=='__main__':unittest.main()
