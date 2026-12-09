import tempfile
import unittest
from pathlib import Path

from restoration_current_wrapper_check import check


class CurrentWrapperTests(unittest.TestCase):
    def test_current_and_future_wrappers_are_distinct(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            stage = root / 'stage'
            stage.mkdir()
            current = root / 'root_session587_ABC_native_observer_support.py'
            current.write_text('raise RuntimeError("must not be imported")\n')
            transition = stage / 'transition.py'
            finalizer = stage / 'finalizer.py'
            good_transition = 'import root_session587_ABC_native_observer_support as z\n'
            good_finalizer = (
                "source=(N/'root_session587_ABC_native_observer_support.py').read_text()\n"
                "source=source[:start]+replacement+source[end:]\n"
                "wrapper=N/'root_session589_ABC_native_observer_support.py'\n")
            transition.write_text(good_transition)
            finalizer.write_text(good_finalizer)
            self.assertTrue(check(transition, finalizer, current)['passed'])
            for bad_transition, bad_finalizer in (
                (good_transition.replace('587', '586'), good_finalizer),
                (good_transition, good_finalizer.replace('587', '586')),
                (good_transition.replace('587', '586'), good_finalizer.replace('587', '586')),
            ):
                transition.write_text(bad_transition)
                finalizer.write_text(bad_finalizer)
                with self.assertRaises(ValueError):
                    check(transition, finalizer, current)


if __name__ == '__main__':
    unittest.main()
