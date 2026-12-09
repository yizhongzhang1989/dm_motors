import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import preparation_contract_gate_v2 as gate
from controller_parameter_preflight import reference


class ObservationGateTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)

    def fixture(self, *, causal=False, held=False, endpoint_hold=False):
        protocol = ('causal_negative_p123_active_current26_v1' if causal else
                    'fixed_negative_p123_loaded_release26_v1' if held else
                    'fixed_negative_p123_active_current26_v1')
        window = (23., 26.) if endpoint_hold else (22.5, 25.5) if held else (12., 15.)
        profile = self.root / 'profile.py'
        profile.write_text(f'DURATION=26.\nPROTOCOL={protocol!r}\n'
                           f'RELEASE_KIND={"held_contact" if held else "moving"!r}\n'
                           f'CONTACT_HOLD_WINDOW={window!r}\n'
                           f'PLATEAU_WINDOWS={(window,)!r}\n' +
                           ('RELEASE_WINDOW=(25.55,25.9)\n' if causal else ''))
        measurement = dict(protocol=protocol, fixed_input_duration=26.,
                           release_event_selected_online=causal,
                           release_kind=gate.PROTOCOLS[protocol][2], metric_window_seconds=5.,
                           prospective_release_window=[25.55, 25.9],
                           contact_hold_window=list(window),
                           plateau_windows=[list(window)],
                           free_windows=[] if held else [[21., 25.5]])
        return profile, measurement

    def check(self, profile, measurement):
        path = self.root / 'measurement.json'
        path.write_text(json.dumps(measurement))
        return gate.check_observation(reference(profile), reference(path))

    def test_fixed_moving_causal_and_interior_held_have_margin(self):
        for kwargs, end in [({}, 26.), ({'causal': True}, 25.55), ({'held': True}, 26.)]:
            result = self.check(*self.fixture(**kwargs))
            self.assertEqual(result['earliest_source_end_s'], end)
            self.assertEqual(result['performance_credit'], 0)
            self.assertFalse(result['hardware_admission'])
            self.assertTrue(result['actual_sample_coverage_still_required'])
            self.assertEqual(set(result['checks']['held_0']['checks']), set(gate.HELD_CHANNELS))

    def test_endpoint_hold_is_rejected_even_with_claimed_longer_capture(self):
        p, m = self.fixture(held=True, endpoint_hold=True)
        m['acquisition_windows'] = {c: [0., 31.] for c in gate.HELD_CHANNELS}
        with self.assertRaisesRegex(ValueError, 'bracket margin'):
            self.check(p, m)

    def test_missing_or_changed_windows_and_mode_cannot_skip_gate(self):
        for mode in ('missing', 'short_free', 'hold', 'duration', 'protocol', 'online', 'event', 'kind', 'tail'):
            p, m = self.fixture(causal=True)
            if mode == 'missing': del m['contact_hold_window']
            elif mode == 'short_free': m['free_windows'] = [[21., 25.4]]
            elif mode == 'hold': m['contact_hold_window'] = [11., 14.]
            elif mode == 'duration': m['fixed_input_duration'] = 31.
            elif mode == 'protocol': m['protocol'] = 'unbound'
            elif mode == 'online': m['release_event_selected_online'] = 1
            elif mode == 'event': m['prospective_release_window'] = [25.49, 25.9]
            elif mode == 'kind': m['release_kind'] = 'unbound'
            elif mode == 'tail': m['metric_window_seconds'] = 4.
            with self.assertRaises((ValueError, KeyError), msg=mode): self.check(p, m)

    def test_changed_profile_hash_and_duplicate_constants_rejected(self):
        p, m = self.fixture()
        old = reference(p)
        p.write_text(p.read_text()+'DURATION=31.\n')
        q = self.root/'measurement.json'
        q.write_text(json.dumps(m))
        with self.assertRaises(ValueError): gate.check_observation(old, reference(q))
        with self.assertRaises(ValueError): self.check(p, m)

    def test_composed_gate_uses_same_execution_measurement_and_calls_original(self):
        p, m = self.fixture()
        q = self.root/'measurement.json'
        q.write_text(json.dumps(m))
        manifest = dict(parameter_bundle=dict(measurement=str(q)),
                        observation=dict(profile=reference(p), measurement=reference(q)))
        with patch.object(gate.original, 'check', return_value={'passed': True}) as original:
            self.assertEqual(gate.check(manifest)['version'], 2)
            original.assert_called_once_with(manifest)
        manifest['parameter_bundle']['measurement'] = str(self.root/'other.json')
        with patch.object(gate.original, 'check') as original:
            with self.assertRaises(ValueError): gate.check(manifest)
            original.assert_not_called()


if __name__ == '__main__':
    unittest.main()
