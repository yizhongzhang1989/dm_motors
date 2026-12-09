import copy
import unittest

import numpy as np

from held_surface_reach import assess, POSITIVE_FACE
import test_registered_native_region as registration_test

BIN = registration_test.BIN


class HeldSurfaceReachTests(unittest.TestCase):
    def setUp(self):
        self.fixture = registration_test.RegisteredNativeRegionTests()
        self.fixture.setUp()
        self.band = [-329.0097353496094, -329.002074953125]
        self.out = np.column_stack((np.linspace(2., 5., 376), np.full(376, -329.005126953125)))
        self.held = self.fixture.complete_held()
        self.bind_output(self.held, self.out)

    def bind_output(self, held, out):
        selected = out[(out[:, 0] >= 2.) & (out[:, 0] <= 5.)]
        covered = bool(len(selected) >= 2 and selected[0, 0]-2 <= .02
                       and 5-selected[-1, 0] <= .02 and np.max(np.diff(selected[:, 0])) <= .02)
        median = float(np.median(selected[:, 1]))
        held['legacy']['observations'] = dict(output_B=dict(samples=len(selected),
            median=median, range=float(np.ptp(selected[:, 1])), covered=covered))
        held['checks']['output_B_loaded_region'] = self.band[0] <= median <= self.band[1]
        held['checks']['output_B_coverage'] = covered

    def result(self, **changes):
        args = dict(native_B=self.fixture.samples(), output_B=self.out, held=self.held,
                    reference=self.fixture.reference, epoch=self.fixture.epoch, output_region=self.band)
        args.update(changes)
        return assess(**args)

    def test_population_compatibility_is_not_a_fixed_position_target(self):
        before = copy.deepcopy(self.held)
        inside = self.result()
        self.assertTrue(inside['bounded_loaded_surface_response_supported'])
        self.assertTrue(inside['historical_region_compatible'])
        high_load = copy.deepcopy(self.held)
        high_load['checks']['registered_reference_load_population'] = False
        outside = self.result(native_B=self.fixture.samples(22322), held=high_load)
        self.assertTrue(outside['bounded_loaded_surface_response_supported'])
        self.assertFalse(outside['historical_region_compatible'])
        self.assertFalse(outside['experimental_load_population_compatible'])
        self.assertFalse(outside['registered_reference_compatibility']['held_contact_evidence_supported'])
        self.assertFalse(outside['hardware_admission'])
        self.assertFalse(outside['whole_cycle_qualified'])
        self.assertEqual(self.held, before)

    def test_load_before_surface_or_single_channel_reach_cannot_pass(self):
        self.assertFalse(self.result(native_B=self.fixture.samples(22289))['bounded_loaded_surface_response_supported'])
        out = self.out.copy(); out[:, 1] = -329.0128173828125
        held = copy.deepcopy(self.held); self.bind_output(held, out)
        self.assertFalse(self.result(output_B=out, held=held)['bounded_loaded_surface_response_supported'])
        # A median inside the band cannot hide a sample before its reach edge.
        out = self.out.copy(); out[100, 1] = self.band[0]-.0001
        held = copy.deepcopy(self.held); self.bind_output(held, out)
        self.assertFalse(self.result(output_B=out, held=held)['bounded_loaded_surface_response_supported'])

    def test_every_original_nonregion_failure_is_preserved(self):
        for key in self.held['checks']:
            if key in ['native_B_loaded_region', 'output_B_loaded_region']: continue
            held = copy.deepcopy(self.held); held['checks'][key] = False
            result = self.result(held=held)
            self.assertFalse(result['bounded_loaded_surface_response_supported'], key)
            self.assertFalse(result['checks'][key])

    def test_penetration_cap_and_stationarity_remain_effective(self):
        code = int(np.ceil((POSITIVE_FACE+.05-self.fixture.reference['native_to_absolute_offset']+12.5)/BIN))
        result = self.result(native_B=self.fixture.samples(code))
        self.assertFalse(result['checks']['native_B_original_penetration_limit'])
        self.assertFalse(result['bounded_loaded_surface_response_supported'])
        data = self.fixture.samples(); data[100, 1] += 3; data[100, 2] += 3*BIN
        self.assertFalse(self.result(native_B=data)['bounded_loaded_surface_response_supported'])

    def test_missing_stale_or_ambiguous_evidence_is_not_a_pass(self):
        data = self.fixture.samples()[30:]
        self.assertFalse(self.result(native_B=data)['bounded_loaded_surface_response_supported'])
        out = self.out[10:]; held = copy.deepcopy(self.held); self.bind_output(held, out)
        self.assertFalse(self.result(output_B=out, held=held)['bounded_loaded_surface_response_supported'])
        with self.assertRaises(ValueError): self.result(output_B=self.out[10:])
        with self.assertRaises(ValueError): self.result(output_B=self.out[::-1])
        out = self.out.copy(); out[100, 1] = float('nan')
        with self.assertRaises(ValueError): self.result(output_B=out)
        with self.assertRaises(ValueError): self.result(output_region=[True, 1.])
        with self.assertRaises(ValueError): self.result(epoch=dict(self.fixture.epoch, native_anchor_status=1))
        with self.assertRaises(ValueError): self.result(reference=dict(self.fixture.reference, absolute_region=[-334.68, -334.67]))


if __name__ == '__main__': unittest.main()
