import unittest

from fixed_endpoint_plan_binding import check


class BrokerPlanBindingTests(unittest.TestCase):
    def setUp(self):
        self.sha = '5f78b4f77eb53a2a8685b2e3930d3223a534553210632dc04090f3553ceb385b'
        self.actual = dict(
            backend='virtual', port='', private_fixed_c_endpoint=True,
            physical_fixed_c_endpoint=False,
            fixed_c_endpoint_plan_sha256=self.sha,
            supervision_timeout_ms=20, supervision_duration_ms=40000,
        )

    def test_matching_virtual_and_physical_settings(self):
        self.assertTrue(check(self.actual, self.sha, backend='virtual', port='')['consistent'])
        physical = dict(self.actual, backend='serial', port='/dev/serial/by-id/fixture',
                        private_fixed_c_endpoint=False, physical_fixed_c_endpoint=True)
        result = check(physical, self.sha, backend='serial', port=physical['port'])
        self.assertTrue(result['consistent'])
        self.assertFalse(result['hardware_admission'])

    def test_old_plan_and_changed_protection_or_scope_are_rejected(self):
        changes = dict(
            fixed_c_endpoint_plan_sha256='a3f7de43e0905d4ec86b0d47fb96b876df706ca3f9af60962fabc90aa73f46ec',
            supervision_timeout_ms=100, supervision_duration_ms=40000.,
            private_fixed_c_endpoint=False, physical_fixed_c_endpoint=True,
            backend='serial', port='/dev/ttyACM0',
        )
        for key, value in changes.items():
            with self.subTest(key=key), self.assertRaises(ValueError):
                check(dict(self.actual, **{key: value}), self.sha, backend='virtual', port='')

    def test_missing_readback_and_invalid_input_identity_are_rejected(self):
        missing = dict(self.actual)
        missing.pop('physical_fixed_c_endpoint')
        with self.assertRaises(ValueError):
            check(missing, self.sha, backend='virtual', port='')
        for sha in ('', self.sha.upper(), 'z' * 64):
            with self.subTest(sha=sha), self.assertRaises(ValueError):
                check(self.actual, sha, backend='virtual', port='')


if __name__ == '__main__':
    unittest.main()
