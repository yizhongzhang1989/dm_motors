import copy
import unittest

import numpy as np

from registered_native_region import assess, combine


BIN = 25 / 65535
PERIOD = 65536 * BIN


class RegisteredNativeRegionTests(unittest.TestCase):
    def setUp(self):
        self.reference = dict(axis=2,pmax=12.5,
            native_to_absolute_offset=-325.0050373746846,
            absolute_region=[-328.9929827473862,-328.98993094300687],
            source=dict(path='independent535.json',sha256='a'*64))
        self.epoch = dict(axis=2,pmax=12.5,register80=-329.26171875,
            register80_rx=1.,native_anchor_rx=1.002,native_anchor_code=21609,
            native_anchor_status=0,native_anchor_velocity=-50/4095,
            source=dict(path='audited-epoch.json',sha256='b'*64))
        self.window = [2.,5.]

    def samples(self, code=22317, epoch=None):
        e = self.epoch if epoch is None else epoch
        offset = e['register80'] - (e['native_anchor_code']*BIN-12.5)
        t = np.linspace(*self.window,1501)
        return np.column_stack((t,np.full(len(t),code),
                                np.full(len(t),offset+code*BIN-12.5)))

    def result(self, data=None, **changes):
        args = dict(window=self.window,reference=self.reference,epoch=self.epoch)
        args.update(changes)
        return assess(self.samples() if data is None else data,**args)

    def test_epoch_offset_cannot_change_native_position_decision(self):
        legacy = set()
        for delta in [-BIN,-.7*BIN,0.,.7*BIN,BIN]:
            e = dict(self.epoch,register80=self.epoch['register80']+delta)
            for code, expected in [(22317,True),(22321,True),(22322,False)]:
                with self.subTest(delta=delta,code=code):
                    result = self.result(self.samples(code,e),epoch=e)
                    self.assertEqual(result['registered_region_supported'],expected)
                    self.assertEqual(result['native_median_code'],code)
                    if code == 22322:legacy.add(result['legacy_absolute_region_passed'])
        self.assertEqual(legacy,{False,True})

    def test_even_sample_median_has_no_added_half_code_allowance(self):
        data = self.samples(22321)[:-1]
        data[len(data)//2:,1] += 1
        data[len(data)//2:,2] += BIN
        result = self.result(data)
        self.assertEqual(result['native_median_code'],22321.5)
        self.assertTrue(result['checks']['native_B_loaded_region'])
        self.assertFalse(self.result(self.samples(22322))['checks']['native_B_loaded_region'])

    def test_mapping_identity_and_absolute_turn_are_required(self):
        for change in [dict(axis=1),dict(pmax=6.25),dict(axis=True),dict(source={}),
                       dict(register80=self.epoch['register80']+PERIOD),
                       dict(register80=float('nan')),dict(register80=float('inf'))]:
            with self.subTest(change=change),self.assertRaises(ValueError):
                e = dict(self.epoch,**change)
                self.result(self.samples(epoch=e),epoch=e)
        for missing in [None,{},dict(self.epoch,source=None)]:
            with self.assertRaises(ValueError):self.result(epoch=missing)
        # Matching the wrong physical axis must not yield a B-region result.
        with self.assertRaises(ValueError):
            self.result(reference=dict(self.reference,axis=1),epoch=dict(self.epoch,axis=1))

    def test_real_disabled_recent_anchor_required(self):
        for change in [dict(native_anchor_code=21609.1),dict(native_anchor_code=65536),
                       dict(native_anchor_status=1),dict(native_anchor_velocity=.11),
                       dict(native_anchor_rx=.9),dict(native_anchor_rx=1.021),
                       dict(native_anchor_rx=2.1),dict(register80=-329.3)]:
            with self.subTest(change=change),self.assertRaises(ValueError):
                self.result(epoch=dict(self.epoch,**change))

    def test_mixed_epoch_and_per_trial_fitted_shift_are_rejected(self):
        data = self.samples()
        data[100:,2] += .2*BIN
        with self.assertRaises(ValueError):self.result(data)
        data = self.samples()
        data[:,2] += .2*BIN
        with self.assertRaises(ValueError):self.result(data)

    def test_missing_coverage_cannot_pass_even_inside_region(self):
        data = self.samples()
        for selected in [data[20:],data[:-20],np.delete(data,slice(400,430),axis=0),
                         data[np.isin(np.arange(len(data)),[0,len(data)-1])]]:
            result = self.result(selected)
            self.assertTrue(result['checks']['native_B_loaded_region'])
            self.assertFalse(result['registered_region_supported'])

    def test_nonfinite_order_fractional_codes_and_wrap_are_rejected(self):
        for index,value in [((500,0),float('nan')),((500,1),22317.1),
                            ((500,1),65536),((500,2),float('inf'))]:
            data = self.samples();data[index] = value
            with self.assertRaises(ValueError):self.result(data)
        data = self.samples();data[500,0] = data[499,0]
        with self.assertRaises(ValueError):self.result(data)
        data = self.samples();data[500,1] = 65535
        with self.assertRaises(ValueError):self.result(data)
        with self.assertRaises(ValueError):self.result(self.samples()[::-1])
        with self.assertRaises(ValueError):self.result(self.samples()[:,:2])

    def test_bad_reference_cannot_be_inferred_from_observations(self):
        for change in [dict(absolute_region=[1.,2.]),dict(absolute_region=[-329.,-329.]),
                       dict(absolute_region=[-340.,-320.]),dict(native_to_absolute_offset=None),
                       dict(pmax=-12.5),dict(source=dict(path='ref',sha256='bad'))]:
            with self.subTest(change=change),self.assertRaises(ValueError):
                self.result(reference=dict(self.reference,**change))
        with self.assertRaises(ValueError):self.result(reference=None)
        with self.assertRaises(ValueError):self.result(required_gap=.021)

    def complete_held(self):
        checks = {f'{c}_{a}_{k}':True for c in ('native','output') for a in 'ABC'
                  for k in ('coverage','stationary')}
        checks.update(native_B_loaded_region=True,B_mean_load_evidence=True,
                      B_reported_sustained_load=True,output_B_loaded_region=True)
        return dict(checks=checks,legacy=dict(window=self.window),
                    held_contact_evidence_supported=True)

    def test_combination_preserves_each_other_failure_and_original_result(self):
        original = self.complete_held();before = copy.deepcopy(original)
        for name in original['checks']:
            if name == 'native_B_loaded_region':continue
            held = copy.deepcopy(original);held['checks'][name] = False
            result = combine(held,self.result())
            self.assertFalse(result['held_contact_evidence_supported'],name)
            self.assertFalse(result['checks'][name])
        result = combine(original,self.result(self.samples(22322)))
        self.assertFalse(result['held_contact_evidence_supported'])
        self.assertEqual(result['original_held'],before)
        self.assertEqual(original,before)
        self.assertFalse(result['hardware_admission'])
        with self.assertRaises(ValueError):combine({},self.result())
        with self.assertRaises(ValueError):combine(None,self.result())
        with self.assertRaises(ValueError):combine(dict(original,legacy=None),self.result())
        with self.assertRaises(ValueError):combine(original,dict(self.result(),window=[3.,6.]))
        held = copy.deepcopy(original);held['checks']['B_mean_load_evidence'] = 1
        with self.assertRaises(ValueError):combine(held,self.result())


if __name__ == '__main__':
    unittest.main()
