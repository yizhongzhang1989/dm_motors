import copy
import struct
import unittest

from native_witnessed_release_proof import WitnessedJointProof
from native_mode4_move_proof import FC,FD,POSITION_BIN
import native_mode4_motion_release_plan as plan
from test_native_mode4_move import feedback,task_request


class WitnessedProofTest(unittest.TestCase):
    def test_initial_metadata_waits_for_complete_fresh_disabled_raw_discovery(self):
        from test_native_motion_feedback import sample
        p=WitnessedJointProof('test');b,v=sample(active=False)
        p.observe_native_feedback(1,v,1.001)
        self.assertEqual(p.motion.pending,{1:{},3:{}})
        self.assertEqual(p.motion_bootstrap_deferred,1)
        for index in range(2):
            ns=1_002_000_000+index*2_000_000;values={}
            for axis in(1,2,3):
                if axis==2:p.frame('RX',0,feedback(2,0,pc=8362),ns+axis,ns*1e-9+.0002)
                else:
                    b,v=sample(axis=axis,count=index+2,ns=ns+axis,active=False)
                    p.frame('RX',0,b,ns+axis,ns*1e-9+.0002);values[axis]=v
            if index:
                for axis,v in values.items():p.observe_native_feedback(axis,v,ns*1e-9+.0003)
        self.assertTrue(p.native_ready(ns*1e-9+.001,disabled=True))
        self.assertEqual(p.motion.last_count,{1:3,3:3})

    def test_disabled_discovery_can_discard_unmatched_prefix_but_active_cannot(self):
        from test_native_motion_feedback import sample
        p=WitnessedJointProof('test')
        for i in range(14):
            ns=1_000_000_000+i*2_000_000;now=ns*1e-9+.0003
            p.frame('RX',0,feedback(2,0,pc=8362),ns+2,now)
            for axis in(3,1):
                b,v=sample(axis=axis,count=i+1,ns=ns+axis,pc=40000 if axis==1 else 62000,active=False)
                if not(axis==1 and i==1):p.frame('RX',0,b,ns+axis,now)
                p.observe_native_feedback(axis,v,now)
        self.assertEqual(len(p.motion_bootstrap_resets),1)
        self.assertTrue(p.native_ready(now,disabled=True))
        self.assertEqual(p.motion.last_count,{1:14,3:14})
        p.armed_at=now
        b,v=sample(axis=1,count=16,ns=1_028_000_001,pc=40000,active=False)
        p.frame('RX',0,b,1_028_000_001,1.0283)
        with self.assertRaisesRegex(ValueError,'counter gap'):p.observe_native_feedback(1,v,1.0283)
        self.assertEqual(len(p.motion_bootstrap_resets),1)

    def test_hardware_admission_binds_actual_driver_and_startup_envelope(self):
        from native_mode4_move import verify_witnessed_driver
        digest='a'*64;evidence=dict(actual_witnessed_motion_passed=True,candidate_driver_sha256=digest)
        parameters=dict(mode=1,mode4_safe_activation=True,mode4_activation_velocity_limit=.02,
            mode4_command_velocity_limit=.04,mode4_activation_current_ratio=.06,mode4_max_position_excursion=.05)
        verify_witnessed_driver(evidence,digest,parameters)
        for fault in('no_actual_motion','other_binary','old_cap','larger_cap','changed_activation'):
            e=copy.deepcopy(evidence);p=copy.deepcopy(parameters);sha=digest
            if fault=='no_actual_motion':e['actual_witnessed_motion_passed']=False
            elif fault=='other_binary':sha='b'*64
            elif fault=='old_cap':p.pop('mode4_command_velocity_limit')
            elif fault=='larger_cap':p['mode4_command_velocity_limit']=.05
            else:p['mode4_activation_velocity_limit']=.04
            with self.assertRaises(RuntimeError,msg=fault):verify_witnessed_driver(e,sha,p)

    def raw(self,p,t,delta=0.,active=True,reverse=False):
        p.test_count+=1
        for axis,origin in ((1,40000),(2,8362),(3,62000)):
            offset=round(delta/POSITION_BIN)*(1 if axis==3 else -1)if axis in(1,3)else 0
            b=feedback(axis,int(active and axis in(1,3)),pc=origin+offset)
            ns=round(t*1e9)+axis;q=-12.5+((b[1]<<8)|b[2])*POSITION_BIN
            v=dict(motor_id=axis,feedback_count=p.test_count,receive_time=ns*1e-9,position=q,native_position=q,
                absolute_position=q,absolute_position_valid=True,position_wraps=0,target_active=active,
                velocity=-50+((b[3]<<4)|(b[4]>>4))*100/4095,torque=-10+(((b[4]&15)<<8)|b[5])*20/4095)
            if reverse and axis in(1,3):p.observe_native_feedback(axis,v,t+.0001)
            p.frame('RX',0,b,ns,t+.0002)
            if not reverse and axis in(1,3):p.observe_native_feedback(axis,v,t+.0003)

    def a_source_and_wire(self,p,t):
        while p.test_a_start+p.test_a_seq*.01<=t:
            due=p.test_a_start+p.test_a_seq*.01;p.test_a_seq+=1;ns=round(due*1e9)
            msg=dict(client_id='test',token='',request_id=0,valid_for=.03,sequence=p.test_a_seq,
                hold_until_lease_expiry=False,header=dict(stamp=dict(sec=ns//10**9,nanosec=ns%10**9)),target=copy.deepcopy(p.a.target))
            p.a.source_message(msg,due+.0001,ns+100000)
        p.frame('TX',1,p.a.wire,round(t*1e9),t+.0001)

    def prepared(self,stationary=False,reverse=False,end=.36,tick=True):
        p=WitnessedJointProof('test');p.test_count=0;p.test_a_seq=0;p.test_a_start=1.0045
        for axis,pc in((1,40000),(2,8362),(3,62000)):
            p.frame('RX',0,feedback(axis,0,pc=pc),999_000_000+axis,.9991)
        self.raw(p,1.,active=False,reverse=reverse)
        p.mode_writes=[dict(mode=4,ns=1_000_100_000)]
        p.frame('TX',2047,bytes([3,0,51,26,0,0,0,0]),1_001_000_000,1.001)
        p.frame('RX',0,bytes([3,0,51,26,0,0,0,0]),1_002_000_000,1.002)
        p.arm(1.003,-12.5+62000*POSITION_BIN);p.watching=True
        p.frame('TX',1,FC,1_004_000_000,1.004)
        self.a_source_and_wire(p,1.005)
        # Only A is active before C's own FC.
        b=feedback(1,1,pc=40000);p.frame('RX',0,b,1_006_000_001,1.0061)
        q=-12.5+40000*POSITION_BIN
        p.observe_native_feedback(1,dict(motor_id=1,feedback_count=2,receive_time=1.006000001,position=q,native_position=q,
            absolute_position=q,absolute_position_valid=True,position_wraps=0,target_active=True,
            velocity=-50+2048*100/4095,torque=-10+2048*20/4095),1.0062)
        # Preserve independent counters on both axes during the startup transition.
        b=feedback(3,0,pc=62000);p.frame('RX',0,b,1_006_000_003,1.0061)
        q=-12.5+62000*POSITION_BIN
        p.observe_native_feedback(3,dict(motor_id=3,feedback_count=2,receive_time=1.006000003,position=q,native_position=q,
            absolute_position=q,absolute_position_valid=True,position_wraps=0,target_active=False,
            velocity=-50+2048*100/4095,torque=-10+2048*20/4095),1.0062)
        p.test_count=2
        p.frame('TX',771,struct.pack('<fHH',p.anchor,2,600),1_007_000_000,1.007)
        p.frame('TX',771,FC,1_008_000_000,1.008)
        request=task_request(p);request['task'].update(duration=.85,max_velocity=.04,max_acceleration=.25)
        request['task']['target'].update(position=p.anchor+.012,velocity_limit=.04)
        p.accept_task(request,1.009,'test');p.task_seen_at=1.009
        for i in range(1,round(end/.002)+1):
            elapsed=i*.002;t=p.task_at+elapsed;delta,_=plan.move_sample(elapsed)
            self.a_source_and_wire(p,t)
            p.frame('TX',771,struct.pack('<fHH',p.anchor+delta,4,600),round(t*1e9),t+.0001)
            self.raw(p,t,0 if stationary else delta,reverse=reverse)
            if tick:p.tick(t+.0004)
        p.test_now=t+.0005
        return p

    def test_native_ready_required_before_arm_and_profile_cannot_mix(self):
        p=WitnessedJointProof('test')
        with self.assertRaisesRegex(RuntimeError,'native A/C'):p.arm(1.,11.2)
        for method in (p.configure_moving_release,p.configure_velocity_comparison,p.configure_endpoint_dwell):
            with self.assertRaises(RuntimeError):method()

    def test_both_native_callback_orders_supply_same_motion(self):
        results=[]
        for reverse in(False,True):
            p=self.prepared(reverse=reverse);d=p.propose_release(p.test_now,'test','lease')
            self.assertIsNotNone(d);p.begin_release(d,p.test_now+.0001,'test');results.append(d['motion'])
        self.assertEqual(results[0],results[1])

    def test_independent_task_callback_times_use_same_observed_wire_origin(self):
        parent=self.prepared(end=.354);monitor=copy.deepcopy(parent)
        monitor.task_at+=.004
        d=parent.propose_release(parent.test_now,'test','lease')
        self.assertIsNotNone(d)
        monitor.begin_release(d,parent.test_now+.0001,'test')
        self.assertEqual(monitor.release['definition'],d)
        self.assertEqual(monitor.task_motion_start_ns,parent.task_motion_start_ns)

    def test_independent_input_wait_keeps_original_ack_deadline(self):
        parent=self.prepared();d=parent.propose_release(parent.test_now,'test','lease')
        monitor=copy.deepcopy(parent);last=monitor.motion.history[3].pop()
        self.assertFalse(monitor.release_inputs_ready(d,parent.test_now+.0001))
        monitor.motion.history[3].append(last)
        self.assertTrue(monitor.release_inputs_ready(d,parent.test_now+.0005))
        monitor.begin_release(d,parent.test_now+.0005,'test')
        self.assertEqual(monitor.release['definition'],d)
        with self.assertRaisesRegex(RuntimeError,'input wait exceeds4ms'):
            monitor.release_inputs_ready(d,parent.test_now+.0041)

    def test_same_plan_without_physical_motion_never_proposes(self):
        p=self.prepared(stationary=True);self.assertIsNone(p.propose_release(p.test_now,'test','lease'))
        p=self.prepared(stationary=True,end=.462,tick=False)
        with self.assertRaisesRegex(RuntimeError,'No A/C motion witness'):p.activation_deadlines(p.test_now)

    def test_forged_motion_reference_velocity_or_late_ack_refused(self):
        for fault in('motion','position','velocity','late'):
            p=self.prepared();d=p.propose_release(p.test_now,'test','lease');now=p.test_now+.0001
            if fault=='motion':d['motion']['axes']['1']['0.02']['directed_bins']+=1
            elif fault=='position':d['reference_position']+=.0001
            elif fault=='velocity':d['reference_velocity']-=.001
            else:now+=.005
            with self.assertRaises((RuntimeError,ValueError),msg=fault):p.begin_release(d,now,'test')

    def test_full_six_position_wire_join_and_TTL(self):
        p=self.prepared();d=p.propose_release(p.test_now,'test','lease');p.begin_release(d,p.test_now+.0001,'test')
        for step in range(41):
            t=d['start']+step*.002;seq=min(6,step//5+1)
            self.a_source_and_wire(p,t)
            if step%5==0 and step<30:
                ns=round(t*1e9);msg=dict(client_id='test',token='lease',sequence=seq,request_id=0,valid_for=.03,hold_until_lease_expiry=False,
                    header=dict(stamp=dict(sec=ns//10**9,nanosec=ns%10**9)),target=dict(mode=4,position=p.release_position(seq),velocity_limit=.04,
                    current_ratio=(p.release_current(seq)+.5)/10000,velocity=0.,torque=0.,kp=0.,kd=0.))
                # Use the same midpoint encoding helper as the real sender.
                from native_mode4_release_plan import current_ratio
                msg['target']['current_ratio']=current_ratio(p.release_current(seq))
                p.accept_setpoint(msg,t+.0001,ns+100000)
            q=p.release_position(seq);p.frame('TX',771,struct.pack('<fHH',q,4,p.release_current(seq)),round(t*1e9),t+.0002)
            if step==0:p.note_task_event(dict(state=3,result=dict(success=False,message='Superseded by a newer manual target')),t+.0003)
            self.raw(p,t+.0001,q-p.anchor);p.tick(t+.0005)
        stop=d['start']+.081;p.frame('TX',771,FD,round(stop*1e9),stop+.0001)
        p.frame('RX',0,feedback(3,0,pc=p.latest[3]['pc']),round((stop+.001)*1e9),stop+.0011)
        result=p.completed_release();self.assertEqual(sorted(result['matched_sequences']),list(range(1,7)))
        self.assertEqual(result['last_current'],1);self.assertFalse(result['pending_wire'])
        with self.assertRaises(RuntimeError):p.seal_a(stop+.002,normal=True)

    def test_stale_native_feedback_remains_failure(self):
        p=self.prepared()
        with self.assertRaisesRegex(RuntimeError,'Native A/C motion feedback missing'):p.activation_deadlines(p.test_now+.021)

    def test_first_low_wire_rechecks_later_motion_in_either_callback_order(self):
        for reverse in(False,True):
            for stopped in(False,True):
                with self.subTest(reverse=reverse,stopped=stopped):
                    p=self.prepared();d=p.propose_release(p.test_now,'test','lease')
                    p.begin_release(d,p.test_now+.0001,'test')
                    initial=p.motion.history[3][-1]['position']-p.anchor
                    low=d['start']+.030
                    for step in range(1,18):
                        t=p.test_now+step*.002
                        if t>=low:break
                        delta=initial if stopped else plan.move_sample(t-p.task_at)[0]
                        self.raw(p,t,delta,reverse=reverse)
                    # A TX event can precede either callback carrying its final
                    # pre-event input; the proof waits for consecutive joins.
                    p.release['first_low_ns']=round(low*1e9)
                    p.confirm_first_low_motion(low+.0001)
                    self.assertIsNone(p.first_low_motion)
                    delta=initial if stopped else plan.move_sample(low+.001-p.task_at)[0]
                    if stopped:
                        with self.assertRaisesRegex(RuntimeError,'motion ceased'):
                            self.raw(p,low+.001,delta,reverse=reverse)
                        self.assertFalse(p.first_low_motion['passed'])
                    else:
                        self.raw(p,low+.001,delta,reverse=reverse)
                        self.assertTrue(p.first_low_motion['passed'])
                        self.assertEqual(p.first_low_motion['end'],round(low*1e9)*1e-9)

    def test_first_low_wire_missing_join_has_bounded_deadline(self):
        p=self.prepared();d=p.propose_release(p.test_now,'test','lease')
        p.begin_release(d,p.test_now+.0001,'test')
        p.release['first_low_ns']=round((d['start']+.01)*1e9)
        with self.assertRaisesRegex(RuntimeError,'evidence missing20ms'):
            p.confirm_first_low_motion(d['start']+.0301)


if __name__=='__main__':unittest.main()
