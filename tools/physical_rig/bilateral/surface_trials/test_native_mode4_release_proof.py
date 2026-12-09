import copy,struct,unittest
from native_mode4_release_proof import ReleaseProof
from native_mode4_move_proof import FC,FD
from test_native_mode4_move import feedback,task_request
import native_mode4_release_plan as plan


class ReleaseProofTest(unittest.TestCase):
    def ready(self,begin=True):
        p=ReleaseProof()
        for a in(1,2,3):p.frame('RX',0,feedback(a),10**9+a,1.001)
        p.arm(1.002,11.2296)
        p.frame('TX',771,struct.pack('<fHH',p.anchor,2,600),1003000000,1.003)
        p.frame('TX',771,FC,1004000000,1.004)
        p.frame('TX',771,struct.pack('<fHH',p.anchor,2,600),1005000000,1.005)
        p.accept_task(task_request(p),1.006,'test');p.task_seen_at=1.006
        p.frame('TX',771,struct.pack('<fHH',p.endpoint,2,600),2119000000,2.119)
        for a in(1,2,3):p.frame('RX',0,feedback(a,int(a==3)),2120000000+a,2.12001)
        definition=dict(start=2.125,endpoint=p.endpoint,source='test',token='lease')
        if begin:p.begin_release(definition,2.121,'test')
        return p,definition

    def message(self,d,seq):
        ns=round((d['start']+(seq-1)*.01)*1e9)
        return dict(header=dict(stamp=dict(sec=ns//10**9,nanosec=ns%10**9),frame_id=''),client_id='test',token='lease',
            sequence=seq,request_id=0,valid_for=.03,hold_until_lease_expiry=False,
            target=dict(mode=4,position=d['endpoint'],velocity_limit=.02,current_ratio=plan.current_ratio(plan.sample((seq-1)*.01)),
                velocity=0.,torque=0.,kp=0.,kd=0.))

    def event(self):
        return dict(state=3,task_id=10,client_id='test',result=dict(success=False,message='Superseded by a newer manual target'))

    def test_full_ramp_through_driver_TTL_and_disabled_confirmation(self):
        p,d=self.ready();p.watching=True
        for step in range(186):
            now=d['start']+step*.002
            if step%5==0 and step<175:
                seq=step//5+1;p.accept_setpoint(self.message(d,seq),now+.0001,round((now+.0001)*1e9))
                if seq==1:p.note_task_event(self.event(),now+.0002)
            code=plan.sample(min(step*.002,.349))
            p.frame('TX',771,struct.pack('<fHH',p.endpoint,2,code),round(now*1e9),now+.0002)
            for a in(1,2,3):p.frame('RX',0,feedback(a,int(a==3)),round(now*1e9)+a,now+.0003)
            p.tick(now+.0003)
        now=d['start']+.371;p.frame('TX',771,FD,round(now*1e9),now)
        for a in(1,2,3):p.frame('RX',0,feedback(a),round((now+.001)*1e9)+a,now+.0011)
        r=p.completed_release();self.assertEqual(r['last_sequence'],35);self.assertEqual(r['last_current'],1)
        self.assertGreaterEqual((p.fd-r['first_low_ns'])*1e-9,.05)

    def test_handover_requires_actual_fixed_endpoint_and_correct_owner_window(self):
        for key,value in [('start',2.0),('endpoint',11.24),('token','other'),('source','other')]:
            p,d=self.ready(False);d[key]=value
            with self.subTest(key=key),self.assertRaises(RuntimeError):p.begin_release(d,2.121,'test')
        p,d=self.ready(False);p.last_target_q-=.001
        with self.assertRaisesRegex(RuntimeError,'fixed endpoint'):p.begin_release(d,2.121,'test')
        p,d=self.ready()
        with self.assertRaises(RuntimeError):p.begin_release(d,2.122,'test')

    def test_source_rejects_foreign_held_stale_sequences_and_changed_targets(self):
        changes=[('client_id','foreign'),('token','wrong'),('hold_until_lease_expiry',True),('valid_for',.1),('sequence',2),('request_id',1)]
        for key,value in changes:
            p,d=self.ready();v=self.message(d,1);v[key]=value
            with self.subTest(key=key),self.assertRaises(RuntimeError):p.accept_setpoint(v,2.126,2126000000)
        for key,value in [('current_ratio',0.),('current_ratio',.03),('position',11.24),('velocity_limit',0.),('kp',1.)]:
            p,d=self.ready();v=self.message(d,1);v['target'][key]=value
            with self.subTest(key=key,value=value),self.assertRaises(RuntimeError):p.accept_setpoint(v,2.126,2126000000)
        p,d=self.ready();v=self.message(d,1)
        with self.assertRaisesRegex(RuntimeError,'late/stale'):p.accept_setpoint(v,2.15,2150000000)
        p.accept_setpoint(v,2.126,2126000000)
        with self.assertRaisesRegex(RuntimeError,'sequence'):p.accept_setpoint(v,2.127,2127000000)

    def test_raw_wire_rejects_zero_increase_step_position_and_velocity(self):
        for q,v,i in [(11.2346,2,0),(11.2346,2,300),(11.2346,0,600),(11.24,2,600)]:
            p,d=self.ready()
            with self.subTest(q=q,v=v,i=i),self.assertRaises(RuntimeError):
                p.frame('TX',771,struct.pack('<fHH',q,v,i),2126000000,2.126)
        p,d=self.ready();q=d['endpoint']
        p.frame('TX',771,struct.pack('<fHH',q,2,600),2126000000,2.126)
        p.frame('TX',771,struct.pack('<fHH',q,2,581),2136000000,2.136)
        with self.assertRaisesRegex(RuntimeError,'resumed'):p.frame('TX',771,struct.pack('<fHH',q,2,600),2138000000,2.138)
        with self.assertRaises(RuntimeError):p.frame('TX',771,struct.pack('<fHH',q,2,500),2140000000,2.14)

    def test_independent_source_handover_and_expiry_deadlines(self):
        p,d=self.ready()
        with self.assertRaisesRegex(RuntimeError,'observed20ms'):p.activation_deadlines(2.146)
        p.accept_setpoint(self.message(d,1),2.126,2126000000)
        with self.assertRaisesRegex(RuntimeError,'handover missing'):p.activation_deadlines(2.166)
        p.note_task_event(self.event(),2.127)
        with self.assertRaisesRegex(RuntimeError,'expiry FD'):p.activation_deadlines(2.176)
        with self.assertRaises(RuntimeError):p.completed_release()

    def test_abrupt_stop_cannot_pass_final_hold_and_recoil_is_still_checked(self):
        p,d=self.ready();p.accept_setpoint(self.message(d,1),2.126,2126000000);p.note_task_event(self.event(),2.127)
        p.frame('TX',771,struct.pack('<fHH',p.endpoint,2,600),2126000000,2.126)
        p.frame('TX',771,FD,2156000000,2.156)
        p.frame('RX',0,feedback(),2157000000,2.157)
        with self.assertRaisesRegex(RuntimeError,'final nonzero'):p.completed_release()
        p.completed_release(source_loss=True)
        with self.assertRaisesRegex(RuntimeError,'Measured velocity'):
            p.frame('RX',0,feedback(velocity=-.10989),2161000000,2.161)
        with self.assertRaises(RuntimeError):p.frame('TX',771,struct.pack('<fHH',p.endpoint,2,600),2162000000,2.162)
        s=p.summary();p.release['last_current']=1;self.assertEqual(s['release']['last_current'],600)

    def test_disabled_state_waits_for_raw_only_after_observed_FD_with_10ms_deadline(self):
        from native_mode4_move import Observation
        p,d=self.ready();p.frame('TX',771,FD,2156000000,2.156)
        o=Observation.__new__(Observation);o.p=p;o.rows=[];o.pending_disabled_state=None
        state=dict(host_fault=False,device_fault=False,output_inhibited=True,mode=4,error='command publisher timeout',
            target_active=False,task_active=False,phase=0,status=0,feedback_receive_time=2.157)
        o.check_state_flags(3,state,2.1575);self.assertIsNotNone(o.pending_disabled_state);self.assertIsNone(p.coff)
        with self.assertRaisesRegex(RuntimeError,'raw confirmation10ms'):o.resolve_disabled_state(2.168)
        p.frame('RX',0,feedback(),2157000000,2.158);o.resolve_disabled_state(2.1581)
        self.assertIsNone(o.pending_disabled_state);self.assertEqual(p.coff,2157000000)
        for update in[dict(host_fault=True),dict(device_fault=True),dict(target_active=True),dict(error='other')]:
            with self.subTest(update=update),self.assertRaises(RuntimeError):o.check_state_flags(3,dict(state,**update),2.159)
        p.fd=None;p.coff=None
        with self.assertRaises(RuntimeError):o.check_state_flags(3,state,2.16)

    def test_stopping_state_can_lead_FD_callback_but_never_proves_it(self):
        from native_mode4_move import Observation
        p,d=self.ready();p.accept_setpoint(self.message(d,1),2.126,2126000000);p.note_task_event(self.event(),2.127)
        p.frame('TX',771,struct.pack('<fHH',p.endpoint,2,600),2126000000,2.126)
        o=Observation.__new__(Observation);o.p=p;o.rows=[];o.pending_disabled_state=None
        state=dict(host_fault=False,device_fault=False,output_inhibited=True,mode=4,
            error='Setpoint validity expired',target_active=False,task_active=False,active_source='',
            phase=3,status=1,feedback_receive_time=2.155)
        for update in[dict(host_fault=True),dict(device_fault=True),dict(target_active=True),dict(error='other'),
                      dict(phase=2),dict(active_source='foreign'),dict(feedback_receive_time=2.12)]:
            with self.subTest(update=update),self.assertRaises(RuntimeError):o.check_state_flags(3,dict(state,**update),2.157)
        self.assertTrue(o.check_state_flags(3,state,2.157));self.assertIsNone(p.fd);self.assertIsNone(p.coff)
        o.check_state_flags(3,state,2.162)
        self.assertAlmostEqual(o.pending_disabled_state['deadline'],2.167)
        with self.assertRaisesRegex(RuntimeError,'raw confirmation10ms'):o.resolve_disabled_state(2.168)
        p.frame('TX',771,FD,2156000000,2.163);o.resolve_disabled_state(2.163)
        self.assertIsNone(o.pending_disabled_state);self.assertIsNone(p.coff)
        p.frame('RX',0,feedback(),2164000000,2.1641)
        self.assertEqual(p.coff,2164000000)

    def test_actual_setpoint_expiry_reason_requires_stream_and_timed_FD(self):
        p,d=self.ready();state=dict(host_fault=False,device_fault=False,output_inhibited=True,mode=4,
            error='Setpoint validity expired',target_active=False,task_active=False,phase=3,status=1)
        with self.assertRaises(RuntimeError):p.check_state_flags(3,state,2.13)
        p.accept_setpoint(self.message(d,1),2.126,2126000000)
        with self.assertRaises(RuntimeError):p.check_state_flags(3,state,2.15)
        p.frame('TX',771,FD,2156000000,2.156);p.check_state_flags(3,state,2.157)
        for update in[dict(host_fault=True),dict(device_fault=True),dict(target_active=True),dict(error='other'),dict(phase=2)]:
            with self.subTest(update=update),self.assertRaises(RuntimeError):p.check_state_flags(3,dict(state,**update),2.157)
        with self.assertRaises(RuntimeError):p.check_state_flags(3,state,2.207)
        p.release['last_source']=2.15
        with self.assertRaises(RuntimeError):p.check_state_flags(3,state,2.158)


if __name__=='__main__':unittest.main(verbosity=2)
