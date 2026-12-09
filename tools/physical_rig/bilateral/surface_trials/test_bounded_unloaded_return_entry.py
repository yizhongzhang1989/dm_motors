"""The bounded profile retains the original passive-origin admission gate."""
import copy
import json
import types
import unittest
from unittest.mock import patch
from test_unloaded_paired_entry import PairedEntryTests, BIN
from build_unloaded_runtime import reference
import unloaded_task_context as context


class BoundedEntryTests(unittest.TestCase):
    def setUp(self):
        PairedEntryTests.setUp(self)
        self.baseline['profile_id']=context.BOUNDED_RETURN_ID
        self.path.write_text(json.dumps(self.baseline))
        self.profile.update(profile_id=context.BOUNDED_RETURN_ID,
                            provenance=dict(passive=reference(self.path)))
        after=self.root/'after.json';after.write_text(json.dumps(self.initial))
        self.config=dict(role='active',profile=self.profile,entry_result=dict(after=reference(after)))

    def check_entry(self, initial):
        with patch.object(context,'configuration',return_value=self.config),patch.object(
                context.importlib,'import_module',return_value=types.SimpleNamespace(entry=lambda p:None)):
            return context.verify_entry(initial)

    def test_valid_return_admitted(self):
        self.assertTrue(self.check_entry(self.initial))

    def test_passive_qualification_cannot_be_omitted(self):
        self.profile['provenance']={}
        with self.assertRaisesRegex(ValueError,'requires its qualified passive baseline'):
            self.check_entry(self.initial)

    def test_recent_entry_cannot_hide_cumulative_drift(self):
        initial=copy.deepcopy(self.initial);prior=copy.deepcopy(self.initial)
        for key in ('position','native_position'):
            initial['snapshot']['8081']['state'][key]+=3*BIN
            prior['snapshot']['8081']['state'][key]+=2*BIN
        after=self.root/'shifted.json';after.write_text(json.dumps(prior))
        self.config['entry_result']['after']=reference(after)
        with self.assertRaisesRegex(ValueError,'original paired passive baseline'):
            self.check_entry(initial)


if __name__=='__main__':
    unittest.main()
