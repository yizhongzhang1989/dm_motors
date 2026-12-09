"""Synthetic ordering and saved-audit negatives; no ROS or hardware."""
import copy
import itertools
import unittest

from withdrawn_target_reply import WithdrawnTargetReply
from saved_moving_unloaded_withdrawn_target_reply import audit_withdrawn_target


def header(ns):
    return dict(stamp=dict(sec=ns // 10**9, nanosec=ns % 10**9))


def fixture():
    source, event = 'selected_C', 100.
    point = dict(axis=3, client_id=source, request_id=9, sequence=9,
                 header=header(100_000_000_000))
    request = dict(axis=3, client_id=source, request_id=1 << 62, kind=2, operation=10,
                   header=header(100_000_100_000), observed_at=event+.0003)
    reply = dict(axis=3, client_id=source, request_id=1 << 62, kind=2, success=True,
                 header=header(100_000_200_000), observed_at=event+.0005)
    rejected = dict(axis=3, client_id=source, request_id=9, target_sequence=9, kind=11,
                    success=False, message=WithdrawnTargetReply.MESSAGE,
                    header=header(100_000_300_000))
    withdrawal = dict(event_time=event, confirmed_at=event+.001,
                      first_zero=dict(time=event+.0008, observed_at=event+.001, data_hex='7fff7ff0000007ff'))
    return source, event, point, request, reply, rejected, withdrawal


class WithdrawnReplyTest(unittest.TestCase):
    def test_delivery_order_and_original_zero_requirement(self):
        for order in itertools.permutations(('target', 'rejected', 'request', 'reply')):
            with self.subTest(order=order):
                source, event, target, request, reply, rejected, withdrawal = fixture()
                tracker = WithdrawnTargetReply(source)
                req = ack = None
                for i, action in enumerate(order):
                    now = event+.0001+i*.0001
                    if action == 'target':
                        tracker.target(target, now)
                    elif action == 'rejected':
                        tracker.defer(rejected, now, event)
                    elif action == 'request':
                        req = request
                    else:
                        ack = reply
                    tracker.check(now, req, ack, None)
                self.assertTrue(tracker.pending)
                tracker.check(event+.0011, req, ack, withdrawal)
                self.assertFalse(tracker.pending)
                self.assertIsNotNone(tracker.confirmed)

    def saved_fixture(self):
        source, event, target, request, reply, rejected, withdrawal = fixture()
        tracker = WithdrawnTargetReply(source)
        tracker.target(target, event+.0001)
        tracker.defer(rejected, event+.0007, event)
        tracker.check(event+.0011, request, reply, withdrawal)
        proof = dict(sources={'3': source}, failure=None, withdrawn_target_reply=tracker.report(),
                     withdrawal_confirmed=withdrawal)
        start=event-26.;protocol='motion_triggered_unloaded26_v1'
        proof.update(protocol=protocol,plan_started=start,
            release_binding=dict(protocol=protocol,failure=None,event_time=event,first_transition=event+.0003,
                fallback=True,proposal=None,proposal_arrival=None,
                verified=dict(protocol=protocol,started=start,endpoint=event,motion_witness=False)))
        parent = dict(execution_complete=True,start=start,c26=proof,producer_summary=dict(started=start,
            release_protocol=protocol,planned_duration=26.,release_trigger=event,success=True,ended=event+.0003,
            release_received=event+.0002,reason='no_motion_before_fixed_end'))
        monitor = dict(success=True, C26=copy.deepcopy(proof))
        commands = [dict(axis=3, source=source, message_type='MotorSetpoint', sequence=9,
                         stamp_sec=100, stamp_nanosec=0, monotonic_after=event+.0001),
                    dict(axis=3, source=source, message_type='MotorRequest', request_id=1 << 62,
                         stamp_sec=100, stamp_nanosec=100000, monotonic_before=event+.0002)]
        return [parent, monitor, [target], [request], [reply, rejected], commands, event+.0008]

    def test_independent_saved_evidence(self):
        self.assertTrue(audit_withdrawn_target(*self.saved_fixture())['qualified'])
        for case in ('incomplete', 'monitor_failed', 'missing_target', 'new_target', 'duplicate_rejection',
                     'missing_ack', 'wrong_zero', 'late_resolution', 'pending', 'different_sequence',
                     'target_after_neutral', 'wrong_publication_stamp'):
            with self.subTest(case=case):
                args = self.saved_fixture()
                parent, monitor, targets, controls, replies, commands, zero = args
                claim = monitor['C26']['withdrawn_target_reply']
                if case == 'incomplete': parent['execution_complete'] = False
                elif case == 'monitor_failed': monitor['success'] = False
                elif case == 'missing_target': targets.clear()
                elif case == 'new_target': targets[0]['header'] = header(100_000_150_000)
                elif case == 'duplicate_rejection': replies.append(copy.deepcopy(replies[-1]))
                elif case == 'missing_ack': replies.pop(0)
                elif case == 'wrong_zero': args[-1] += .0001
                elif case == 'late_resolution': claim['confirmed']['confirmed_at'] = 100.0041
                elif case == 'pending': claim['pending'] = True
                elif case == 'different_sequence': claim['confirmed']['sequence'] = 8
                elif case == 'target_after_neutral': commands[0]['monotonic_after'] = 100.0003
                elif case == 'wrong_publication_stamp': commands[0]['stamp_nanosec'] = 1
                with self.assertRaises(ValueError): audit_withdrawn_target(*args)

    def test_fixed_endpoint_identity_negatives(self):
        for case in ('start','duration','trigger','late','protocol','failed','observer_start','observer_end','motion'):
            with self.subTest(case=case):
                args=self.saved_fixture();parent,monitor=args[:2];summary=parent['producer_summary']
                if case=='start':summary['started']+=.001
                elif case=='duration':summary['planned_duration']=25.9
                elif case=='trigger':summary['release_trigger']+=.001
                elif case=='late':summary['ended']=100.0041
                elif case=='protocol':summary['release_protocol']='contact_moving_unload_v1'
                elif case=='failed':summary['success']=False
                elif case=='observer_start':monitor['C26']['plan_started']+=.001
                elif case=='observer_end':monitor['C26']['release_binding']['event_time']+=.001
                else:monitor['C26']['release_binding']['verified']['motion_witness']=True
                with self.assertRaises(ValueError):audit_withdrawn_target(*args)

    def test_missing_evidence_and_unexpected_rejection_fail(self):
        source, event, target, request, reply, rejected, withdrawal = fixture()
        tracker = WithdrawnTargetReply(source)
        tracker.defer(rejected, event+.0007, event)
        with self.assertRaises(ValueError): tracker.check(event+.0041, request, reply, withdrawal)
        for field, value in (('client_id', 'other'), ('request_id', 8), ('success', True), ('message', 'other error')):
            row = dict(rejected, **{field: value})
            with self.assertRaises(ValueError): WithdrawnTargetReply(source).defer(row, event+.0007, event)


if __name__ == '__main__':
    unittest.main()
