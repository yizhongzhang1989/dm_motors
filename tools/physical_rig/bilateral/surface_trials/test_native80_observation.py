"""Offline wire/typed mismatch and dual-observer ingress tests; no ROS graph."""
import copy
import importlib.util
import json
import os
from pathlib import Path
import struct
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from native80_observation import Native80Guard, frame_record

W = Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact')
Q = W / 'session1341-native80-recording001'

def sample(start=1_000_000_000, sequence=1):
    value = struct.unpack('<f', struct.pack('<f', -329.83081))[0]
    word = struct.unpack('<I', struct.pack('<f', value))[0]
    row = dict(state=1, valid=True, session_locked=False, device_sample_time_known=False,
               message='', source_id='source', motor_id=2, task_id=0,
               observation_id=sequence, observation_epoch=3, bus_epoch=5,
               profile='j4310_v12', direction=1., software_offset=0.,
               mapping_p=12.5, mapping_v=50., mapping_t=10., raw_value=word,
               native_position=value, requested_steady=start, tx_steady=start+100_000,
               rx_steady=start+200_000, completed_steady=start+300_000,
               missed_slots=0, completed_count=sequence)
    def wire(kind, data, ns):
        return dict(id=2047 if kind=='tx' else 0, length=8, channel=0, fd=False,
                    brs=False, extended=False, rtr=False, error=False, data=data.hex(), ns=ns)
    tx=wire('tx',bytes([2,0,51,80,0,0,0,0]),row['tx_steady'])
    rx=wire('rx',bytes([2,0,51,80])+struct.pack('<I',word),row['rx_steady'])
    return row,tx,rx,(start+400_000)/1e9

def ingest(g,row,tx,rx,at):
    g.accept_wire('tx',tx,round(at*1e9));g.accept_wire('rx',rx,round(at*1e9))
    return g.accept(row,at)

class WireContract(unittest.TestCase):
    def test_exact_native80_raw_pair_and_explicit_schema(self):
        g=Native80Guard('source',5);r,t,x,a=sample();self.assertTrue(ingest(g,r,t,x,a))
        self.assertTrue(g.check(a,a-.001));self.assertEqual(g.latest['schema'],'motor_native80_v1')
        self.assertEqual(g.latest['register_address'],80);self.assertNotIn('output_position',g.latest)
        self.assertEqual(g.finish(a)['valid_correlated'],1)

    def test_typed_and_rx_arrive_before_tx_callback(self):
        g=Native80Guard('source',5);r,t,x,a=sample();g.accept_wire('rx',x,round(a*1e9))
        self.assertFalse(g.accept(r,a));self.assertIsNone(g.latest)
        g.accept_wire('tx',t,round(a*1e9)+1000);self.assertTrue(g.check(a+.000002,a-.001))

    def test_missing_raw_cannot_become_fresh_and_times_out(self):
        g=Native80Guard('source',5);r,t,x,a=sample();self.assertFalse(g.accept(r,a))
        self.assertFalse(g.check(1.019,1.))
        with self.assertRaisesRegex(ValueError,'missing independent'):g.check(1.020,1.)

    def test_identity_schema_mapping_and_timing_rejections(self):
        changes=[{'source_id':'unknown'},{'motor_id':1},{'task_id':2},{'bus_epoch':6},
                 {'observation_epoch':0},{'register_address':81},{'sensor':'output_encoder'},
                 {'output_position':0.},{'mapping_p':25.},{'direction':-1.},
                 {'software_offset':1.},{'device_sample_time_known':True},
                 {'session_locked':True},{'native_position':float('nan')},
                 {'tx_steady':1_000_200_000},{'completed_steady':1_001_000_000},
                 {'requested_steady':980_000_000},{'valid':True,'state':2}]
        for change in changes:
            with self.subTest(change=change):
                g=Native80Guard('source',5);r,t,x,a=sample();r.update(change)
                with self.assertRaises(ValueError):ingest(g,r,t,x,a)

    def test_late_delivery_and_duplicate_typed_point_rejected(self):
        g=Native80Guard('source',5);r,t,x,a=sample();ingest(g,r,t,x,a)
        with self.assertRaisesRegex(ValueError,'duplicate'):g.accept(r,a+.001)
        g=Native80Guard('source',5)
        with self.assertRaisesRegex(ValueError,'late observation'):ingest(g,r,t,x,a+.021)

    def test_wrong_sensor_raw_word_route_and_flags_rejected(self):
        for kind,change in [('tx',{'data':'0200335100000000'}),('rx',{'data':'0200335100000000'}),
                            ('rx',{'data':'0200335000000000'}),('rx',{'id':7}),
                            ('tx',{'fd':True}),('rx',{'rtr':True}),('rx',{'ns':2_000_000_000})]:
            with self.subTest(kind=kind,change=change):
                g=Native80Guard('source',5);r,t,x,a=sample();(t if kind=='tx' else x).update(change)
                with self.assertRaises(ValueError):ingest(g,r,t,x,a)

    def test_duplicate_tx_before_and_after_typed_delivery(self):
        for late in [False,True]:
            with self.subTest(late=late):
                g=Native80Guard('source',5);r,t,x,a=sample();extra=dict(t,ns=t['ns']+10)
                if late:
                    ingest(g,r,t,x,a)
                    with self.assertRaisesRegex(ValueError,'additional TX'):g.accept_wire('tx',extra,round(a*1e9)+100)
                else:
                    g.accept_wire('tx',extra,round(a*1e9))
                    with self.assertRaisesRegex(ValueError,'ambiguous'):ingest(g,r,t,x,a)

    def test_identical_raw_witness_is_idempotent_conflict_is_not(self):
        g=Native80Guard('source',5);r,t,x,a=sample();ingest(g,r,t,x,a)
        self.assertFalse(g.accept_wire('tx',t,round(a*1e9)+10))
        with self.assertRaisesRegex(ValueError,'conflicting'):g.accept_wire('tx',dict(t,data='0200335100000000'),round(a*1e9)+10)
        self.assertEqual(len(g.pairs),1)

    def test_unassigned_reply_inside_recorded_span_rejected_at_finish(self):
        g=Native80Guard('source',5);r,t,x,a=sample();ingest(g,r,t,x,a)
        g.accept_wire('rx',dict(x,ns=x['ns']+1_000_000),round((a+.002)*1e9))
        r,t,x,a=sample(1_004_000_000,2);ingest(g,r,t,x,a)
        with self.assertRaisesRegex(ValueError,'unassigned'):g.finish(a)

    def test_retirement_keeps_raw_history_but_cannot_refresh_control(self):
        g=Native80Guard('source',5);r,t,x,a=sample();ingest(g,r,t,x,a);g.retire(a+.001)
        r,t,x,a=sample(1_004_000_000,2);ingest(g,r,t,x,a)
        self.assertIsNone(g.latest);self.assertFalse(g.rows[-1]['eligible_before_retirement'])
        with self.assertRaisesRegex(ValueError,'retired'):g.check(a,a-.001)
        r['observation_id']=3;r['observation_epoch']=4
        with self.assertRaisesRegex(ValueError,'context changed'):g.accept(r,a)

    def test_invalid_terminal_never_refreshes_and_active_check_fails(self):
        g=Native80Guard('source',5);r,t,x,a=sample();ingest(g,r,t,x,a);old=g.latest
        bad=dict(r,valid=False,state=2);g.accept(bad,a+.001);self.assertIs(g.latest,old)
        with self.assertRaisesRegex(ValueError,'invalid transaction'):g.check(a+.001,a-.001)
        g.retire(a+.002);self.assertEqual(g.finish(a+.003)['valid_correlated'],1)

    def test_unknown_envelope_fields_and_storage_bounds_fail_closed(self):
        g=Native80Guard('source',5);r,t,x,a=sample();del t['channel']
        with self.assertRaises(KeyError):g.accept_wire('tx',t,round(a*1e9))
        g.rows=[{}]*8000
        with self.assertRaisesRegex(ValueError,'bounded observation'):g.accept(r,a)

class ActualTraceAndIngress(unittest.TestCase):
    def test_recorded_full_node_fixed_window_in_two_independent_guards(self):
        d=W/'session1340-active-node-isolated001/startup-corrected'
        result=json.loads((d/'RESULT001.json').read_text());m=next(c for c in result['checks'] if c['name']=='steady_measurement')
        rows=[json.loads(line) for line in (d/'trace.jsonl').read_text().splitlines()]
        points=[row for row in rows if row['kind']=='observation' and m['window_start_ns']<=row['requested_steady']<m['window_end_ns']]
        self.assertEqual(len(points),495);ids={p['observation_id'] for p in points}
        lo=min(p['requested_steady'] for p in points);hi=max(p['rx_steady'] for p in points)
        a=points[0];guards=[Native80Guard(a['source_id'],a['bus_epoch']) for _ in range(2)]
        for row in rows:
            if row['kind']=='observation' and row['observation_id'] in ids:
                for g in guards:g.accept(row,row['arrived_ns']/1e9)
            elif row['kind'] in ['tx','rx'] and lo<=row['received_steady']<=hi:
                # This old trace omitted non-FD envelope flags. This replay covers
                # association/timing only; envelope rejection has separate tests.
                wire=dict(id=row['can_id'],length=len(row['data']),channel=0,fd=row['fd'],brs=row['brs'],extended=False,rtr=False,error=False,data=bytes(row['data']).hex(),ns=row['received_steady'])
                for g in guards:g.accept_wire(row['kind'],wire,row['arrived_ns'])
        reports=[g.finish(rows[-1]['arrived_ns']/1e9) for g in guards]
        self.assertEqual(reports[0],reports[1]);self.assertEqual(reports[0]['valid_correlated'],495)
        (Q/'FIXED-TRACE-CORRELATION001.json').write_text(json.dumps(dict(scope='same fixed2s raw/timing/value window; omitted envelope flags not independently reverified',owner=reports[0],monitor=reports[1]),indent=2)+'\n')

    def test_actual_supervisor_owner_and_monitor_ingress_stays_independent(self):
        sys.path.insert(0,str(Q/'supervisor'))
        spec=importlib.util.spec_from_file_location('native80_candidate_supervisor',Q/'supervisor/supervised_private.py');mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
        class FakeNode:
            def __init__(self):self.subs={}
            def create_client(self,*args):return SimpleNamespace()
            def create_subscription(self,cls,topic,callback,qos):self.subs[topic]=(cls,callback);return SimpleNamespace()
            def create_publisher(self,*args):return SimpleNamespace()
            def count_publishers(self,topic):return 1
        c=json.loads((W/'session1333-physical-task001/CONFIG.json').read_text())
        nodes=[FakeNode(),FakeNode()]
        with patch.object(mod.rclpy,'create_node',side_effect=nodes),patch.object(mod,'PumpHeartbeat',return_value=SimpleNamespace(pulse=lambda:None,close=lambda:None)):
            owner=mod.Observer(c,'owner');monitor=mod.Observer(c,'monitor')
        r,t,x,a=sample(time.monotonic_ns()-500_000);r['source_id']=c['source_id'];r['bus_epoch']=c['epoch']
        def message(wire):return SimpleNamespace(can_id=wire['id'],length=8,channel=0,fd=False,brs=False,extended=False,rtr=False,error=False,data=bytes.fromhex(wire['data']),received_steady=wire['ns'])
        for o in [owner,monitor]:o.observation_tx_callback(message(t))
        owner.rx(message(x));monitor.rx(message(dict(x,data='0200335000000000')))
        typed=mod.MotorPositionObservation(**r)
        owner.observation_callback(typed);monitor.observation_callback(typed)
        self.assertIsNone(owner.error);self.assertIsNotNone(owner.observation.latest)
        self.assertIn('raw value mismatch',monitor.error);self.assertIsNone(monitor.observation.latest)
        self.assertIn('/motor_2/position_observation',nodes[0].subs)
        self.assertNotIn('/motor_2/output_position_observation',nodes[0].subs)
        self.assertIsNot(owner.observation,monitor.observation)

if __name__=='__main__':unittest.main(verbosity=2)
