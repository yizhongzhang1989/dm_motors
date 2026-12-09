"""Boundary retries cannot hide drift, faults, overwritten evidence or time loss."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from build_unloaded_runtime import reference
from coherent_entry_snapshot import acquire
from passive_return_entry import SampleSeparationError
import paired_entry_boundaries as boundary
from unloaded_runtime_context import read
from test_static_held_entry import SAVED, BIN


class BoundaryTest(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.root=Path(self.tmp.name);self.now=100.
        self.original=read(read(reference(SAVED))['result'])
        self.base=read(self.original['after']);self.retime(self.base,99.)
        self.phase=dict(entry_policy='direct_held_static_entry_v1',admission_scope='static_reference_qualification_only',
            maximum_AC_calls=0,maximum_B_calls=0,maximum_AB_calls=0,maximum_controller_startups=0,maximum_core_transition_calls=0,phase_start=98.)
        self.profile=dict(schema=1,profile_id='disabled_static_pose_read_only_v1',role='active',hardware_admission=False,
            anchor=round((self.base['snapshot']['8088']['state']['native_position']+12.5)/BIN),
            provenance=dict(fresh=self.write('original.json',self.base),read_only=True,no_motion_permitted=True))
        self.reader=boundary.StaticPairedBoundaries(self.profile,self.phase,self.base)
        self.addCleanup(patch.stopall)
        patch.object(boundary,'acquire',lambda f,v,d:acquire(f,v,d,clock=lambda:self.now)).start()

    def write(self,name,value):
        p=self.root/name;p.write_text(json.dumps(value));return reference(p)

    def retime(self,value,now,skew=False):
        value['checked_at']=now
        for port,item in value['snapshot'].items():
            item['state_time']=now-.001
            if port in ('8081','8082','8088'):
                item['state']['feedback_receive_time']=now-(.014 if skew and port=='8081' else .001)
                item['state']['feedback_age']=now-item['state']['feedback_receive_time']
        return value

    def sample(self,*,skew=False,drift=0,fault=False):
        self.now+=.01;v=self.retime(copy.deepcopy(self.base),self.now,skew)
        s=v['snapshot']['8081']['state'];s['native_position']=(round((s['native_position']+12.5)/BIN)+drift)*BIN-12.5
        if fault:v['snapshot']['8082']['state']['host_fault']=True
        return v

    def test_both_boundaries_retry_only_skew_and_reconstruct_exact_selected_values(self):
        result={};calls=[]
        for name in ('before','after'):
            def fresh():
                calls.append(name);return self.sample(skew=calls.count(name)==1)
            value=self.reader(name,fresh,self.root/name)
            result[name]=self.write(name+'.json',value)
            self.assertEqual(len(read(self.reader.records[name])['attempts']),2)
        result['boundary_snapshots']=self.reader.records
        self.assertTrue(boundary.verify_records(result,self.profile))
        selected=read(result['after']);selected['checked_at']+=.001
        result['after']=self.write('substituted.json',selected)
        with self.assertRaisesRegex(ValueError,'substituted'):
            boundary.verify_records(result,self.profile)

    def test_after_drift_and_skew_fails_once(self):
        self.reader('before',lambda:self.sample(),self.root/'before');calls=[]
        def fresh():calls.append(1);return self.sample(skew=True,drift=3)
        with self.assertRaisesRegex(ValueError,'drift') as error:
            self.reader('after',fresh,self.root/'after')
        self.assertNotIsInstance(error.exception,SampleSeparationError)
        self.assertEqual(len(calls),1);self.assertFalse(read(self.reader.records['after'])['passed'])

    def test_B_fault_and_skew_fails_once(self):
        calls=[]
        def fresh():calls.append(1);return self.sample(skew=True,fault=True)
        with self.assertRaisesRegex(ValueError,'fault-free'):
            self.reader('before',fresh,self.root/'before')
        self.assertEqual(len(calls),1)

    def test_three_skews_fail_without_selecting_one(self):
        calls=[]
        def fresh():calls.append(1);return self.sample(skew=True)
        with self.assertRaises(SampleSeparationError):self.reader('before',fresh,self.root/'before')
        self.assertEqual(len(calls),3);self.assertIsNone(self.reader.before)

    def test_boundary_order_and_duplicate_do_not_read(self):
        def forbidden():raise AssertionError('No fresh call permitted')
        with self.assertRaises(ValueError):self.reader('after',forbidden,self.root/'bad-after')
        self.reader('before',lambda:self.sample(),self.root/'before')
        with self.assertRaises(ValueError):self.reader('before',forbidden,self.root/'duplicate')

    def test_initial_drift_is_rejected_before_collection(self):
        with self.assertRaisesRegex(ValueError,'drift'):
            boundary.StaticPairedBoundaries(self.profile,self.phase,self.sample(skew=True,drift=3))

    def test_read_only_contract_cannot_admit_motion(self):
        for key in ('maximum_B_calls','maximum_AB_calls','maximum_controller_startups','maximum_core_transition_calls'):
            with self.subTest(key=key),self.assertRaisesRegex(ValueError,'cannot admit'):
                boundary.StaticPairedBoundaries(self.profile,dict(self.phase,**{key:1}),self.base)


if __name__=='__main__':unittest.main()
