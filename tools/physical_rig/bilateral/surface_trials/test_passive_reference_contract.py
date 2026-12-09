import copy
import struct
import unittest
from passive_reference_contract import PassiveReferenceContract, BIN, FD, FC, ZERO


def state(axis, at, **changes):
    row=dict(motor_id=axis,mode=1,ready=True,absolute_position_valid=True,
             host_fault=False,device_fault=False,control_owner='',task_active=False,
             feedback_receive_time=at,position=0.,velocity=0.,torque=0.,phase=0,
             status=0,target_active=False,active_source='',output_inhibited=False)
    row.update(changes);return row


def frame(axis, at, data):
    return dict(can_id=axis,received_steady=round(at*1e9),length=8,data=list(data),
                fd=False,error=False,extended=False,rtr=False)


def read_request(sequence):
    return dict(client_id='readA',kind=12,operation=1,duration=2.,valid_for=.05,
                addresses=[81],raw_values=[],write=False,token='',owner='',mode=0,
                data=False,value=0.,task_id=0,operation_id=0,request_id=sequence)


def observation(at, count=1, epoch=1):
    ns=round(at*1e9)
    return dict(valid=True,state=1,session_locked=False,device_sample_time_known=False,
                motor_id=1,source_id='readA',task_id=0,bus_epoch=123,register_address=81,
                sensor='output_encoder',output_position=0.,raw_value=0,requested_steady=ns,
                tx_steady=ns+100_000,rx_steady=ns+200_000,completed_steady=ns+300_000,
                observation_epoch=epoch,completed_count=count)


def fresh_contract():
    c=PassiveReferenceContract({1:0.,2:0.,3:0.},'C','readA',('stopP','stopM'),123,(32767,33200),99.)
    for a in (1,2,3):c.state(a,state(a,100.),100.)
    c.arm(100.001);c.request_window(read_request(1),100.002)
    c.window_reply(dict(client_id='readA',kind=12,request_id=1,success=True),100.003)
    c.observation(observation(100.004),100.005)
    c.enable_fence(100.006);c.wire(frame(3,100.007,FC),100.008);c.start(100.010)
    return c


class PassiveReferenceTests(unittest.TestCase):
    def test_queued_startup_states_never_qualify_enable(self):
        c=PassiveReferenceContract({1:0.,2:0.,3:0.},'C','readA',('stopP','stopM'),123,(32767,33200),99.)
        for a in (1,2,3):c.state(a,state(a,99.9),100.)
        self.assertEqual(c.latest_state,{})
        c.arm(100.)
        with self.assertRaisesRegex(ValueError,'Missing disabled'):c.enable_fence(100.001)
        with self.assertRaisesRegex(ValueError,'stale'):c.state(1,state(1,99.9),100.002)

    def test_only_queued_readonly_queries_may_be_discarded_before_arm(self):
        c=PassiveReferenceContract({1:0.,2:0.,3:0.},'C','readA',('stopP','stopM'),123,(32767,33200),99.)
        query=frame(2047,99.95,bytes.fromhex('0300cc0000000000'))
        c.wire(query,100.)
        self.assertEqual(len(c.startup_queries_discarded),1)
        for axis,data in ((1,FC),(3,ZERO),(2047,bytes.fromhex('0100555100000000'))):
            with self.assertRaisesRegex(ValueError,'stale'):c.wire(frame(axis,99.95,data),100.)
        c.arm(100.)
        with self.assertRaisesRegex(ValueError,'stale'):c.wire(query,100.)

    def test_passive_motion_allowed_electrical_activity_rejected(self):
        for axis in (1,2):
            for change in (dict(phase=2),dict(status=1),dict(target_active=True),
                           dict(active_source='C'),dict(output_inhibited=True)):
                with self.subTest(axis=axis,change=change):
                    c=fresh_contract()
                    with self.assertRaisesRegex(ValueError,'disabled'):c.state(axis,state(axis,100.02,**change),100.02)
        c=fresh_contract();c.state(1,state(1,100.02,position=.05,velocity=.1),100.02)
        with self.assertRaisesRegex(ValueError,'travel'):c.state(2,state(2,100.02,position=3*BIN),100.02)

    def test_no_A_B_targets_even_during_abort(self):
        for axis in (1,2):
            for abort in (False,True):
                c=fresh_contract()
                if abort:c.abort(100.02)
                with self.assertRaisesRegex(ValueError,'Any A/B target'):c.target(axis,dict(client_id='C'),100.02)

    def test_no_A_B_commands_or_register_writes(self):
        for axis in (1,2):
            for data in (FC,ZERO,bytes.fromhex('7fff7ff0006667ff')):
                c=fresh_contract()
                with self.assertRaisesRegex(ValueError,'A/B native'):c.wire(frame(axis,100.02,data),100.021)
        c=fresh_contract()
        c.wire(frame(1,100.02,FD),100.021)
        c.wire(frame(2047,100.02,bytes([1,0,0x33,81,0,0,0,0])),100.021)
        for data in (bytes([1,0,0x55,81,0,0,0,0]),bytes([1,0,0x33,81,1,0,0,0])):
            with self.assertRaisesRegex(ValueError,'readonly'):c.wire(frame(2047,100.02,data),100.021)

    def test_publish_authority(self):
        for axis in (1,2):
            c=fresh_contract()
            with self.assertRaisesRegex(ValueError,'A/B actuation'):c.permit_operation('parent',axis,2,1,'C',100.02)
        c=fresh_contract()
        with self.assertRaisesRegex(ValueError,'Monitor may only'):c.permit_operation('monitor',3,2,1,'C',100.02)
        with self.assertRaisesRegex(ValueError,'explicit final'):c.permit_operation('monitor',3,2,2,'stopM',100.02)
        c.abort(100.02)
        for a in (1,2,3):c.permit_operation('monitor',a,2,2,'stopM',100.03)
        with self.assertRaisesRegex(ValueError,'identity'):c.permit_operation('monitor',3,2,2,'stopP',100.03)

    def test_normal_withdrawal_must_have_real_neutral_dwell(self):
        c=fresh_contract();end=c.go+26
        with self.assertRaisesRegex(ValueError,'neutral100ms'):c.wire(frame(3,end+.001,FD),end+.002)
        c.wire(frame(3,end+.001,ZERO),end+.002)
        with self.assertRaisesRegex(ValueError,'neutral100ms'):c.wire(frame(3,end+.05,FD),end+.051)
        c.wire(frame(3,end+.102,FD),end+.103);c.final_stop(end+.104)
        c.permit_operation('parent',1,2,2,'stopP',end+.105)
        with self.assertRaisesRegex(ValueError,'Unexpected/repeated'):c.wire(frame(3,end+.110,FC),end+.111)

    def test_initial_window_before_C_enable(self):
        c=PassiveReferenceContract({1:0.,2:0.,3:0.},'C','readA',('stopP','stopM'),123,(32767,33200),99.)
        for a in (1,2,3):c.state(a,state(a,100.),100.)
        c.arm(100.)
        with self.assertRaisesRegex(ValueError,'initial passive'):c.enable_fence(100.001)

    def test_observation_is_finite_no_renewal_and_no_hidden_gap(self):
        c=fresh_contract()
        with self.assertRaisesRegex(ValueError,'declared start'):c.request_window(read_request(2),100.03)
        for change in (dict(write=True),dict(addresses=[80]),dict(duration=2.1),dict(owner='x')):
            d=fresh_contract();q=read_request(2);q.update(change)
            with self.assertRaisesRegex(ValueError,'exact readonly'):d.request_window(q,d.go+4.5)
        c.request_window(read_request(2),c.go+4.5)
        c.window_reply(dict(client_id='readA',kind=12,request_id=2,success=True),c.go+4.501)
        c.observation(observation(c.go+4.502,epoch=2),c.go+4.503)
        c.observation(observation(c.go+4.510,count=2,epoch=2),c.go+4.511)
        with self.assertRaisesRegex(ValueError,'count/gap'):c.observation(observation(c.go+4.54,count=3,epoch=2),c.go+4.541)
        d=fresh_contract()
        for a in (1,2,3):d.state(a,state(a,100.08),100.08)
        with self.assertRaisesRegex(ValueError,'window stale'):d.tick(100.081)

    def test_output_bit_identity_and_lineage(self):
        for change in (dict(bus_epoch=124),dict(source_id='other'),dict(register_address=80),
                       dict(session_locked=True),dict(output_position=.1),dict(observation_epoch=2)):
            c=fresh_contract();v=observation(100.012,count=2);v.update(change)
            with self.subTest(change=change):
                with self.assertRaises(ValueError):c.observation(v,100.013)


if __name__=='__main__':unittest.main()
