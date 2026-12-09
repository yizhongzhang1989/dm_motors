import copy
import unittest
from ac_independent_binding import contract_digest,validate_contract


class BindingTests(unittest.TestCase):
    def test_every_configuration_value_bound(self):
        c=dict(protocol='ac_independent_damping_v1',hardware_admission=True,session='test',
               output='/new/output',identities={'1':{'pmax':12.5}},software={'x':{'path':'/x','sha256':'abc'}})
        c['contract']=contract_digest(c)
        r=dict(hardware_admission=True,session='test',config_sha256=c['contract'],checked_at=10.,
               full_private_pass=True,fresh_core_and_native_binding=True)
        validate_contract(c,r,10.1)
        for change in ['output','identity','software','session','extra']:
            with self.subTest(change=change):
                d=copy.deepcopy(c)
                if change=='output':d['output']='/old/output'
                elif change=='identity':d['identities']['1']['pmax']=25.
                elif change=='software':d['software']['x']['sha256']='def'
                elif change=='session':d['session']='other'
                else:d['new_field']=True
                with self.assertRaisesRegex(ValueError,'digest'):validate_contract(d,r,10.1)

    def test_review_cannot_substitute_for_current_config(self):
        c=dict(protocol='ac_independent_damping_v1',hardware_admission=True,session='test')
        c['contract']=contract_digest(c)
        r=dict(hardware_admission=True,session='test',config_sha256=c['contract'],checked_at=10.,
               full_private_pass=True,fresh_core_and_native_binding=True)
        for key in ['full_private_pass','fresh_core_and_native_binding','hardware_admission']:
            d=dict(r);d[key]=False
            with self.assertRaises(ValueError):validate_contract(c,d,10.1)
        for now in [9.,15.,float('nan')]:
            with self.assertRaises(ValueError):validate_contract(c,r,now)
        with self.assertRaises(ValueError):validate_contract(c,None,10.1)

    def test_private_explicit_and_no_nan(self):
        c=dict(protocol='ac_independent_damping_v1',hardware_admission=False,session='fixture')
        c['contract']=contract_digest(c);validate_contract(c)
        with self.assertRaises(ValueError):contract_digest(dict(c,bad=float('nan')))


if __name__=='__main__':unittest.main()
