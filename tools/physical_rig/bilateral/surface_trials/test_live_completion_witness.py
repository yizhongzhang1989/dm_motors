import unittest
from types import SimpleNamespace
from live_completion_witness import require_live_witness


class Tests(unittest.TestCase):
    def child(self,rows=None,rc=None,eof=False,queued=None):
        rows=list(rows or [])
        return SimpleNamespace(rows=rows,process=SimpleNamespace(poll=lambda:rc),eof=eof,
                               drain=lambda:rows.extend(queued or []))

    def test_current_ready_child_passes(self):
        require_live_witness(self.child([{'type':'READY'}]))

    def test_ready_and_done_together_never_authorize_launch(self):
        with self.assertRaises(RuntimeError):
            require_live_witness(self.child([{'type':'READY'},{'type':'DONE'}]))

    def test_new_done_is_drained_before_deciding(self):
        with self.assertRaises(RuntimeError):
            require_live_witness(self.child([{'type':'READY'}],queued=[{'type':'DONE'}]))

    def test_exit_or_eof_overrides_old_ready(self):
        for child in (self.child([{'type':'READY'}],rc=0),self.child([{'type':'READY'}],rc=1),
                      self.child([{'type':'READY'}],eof=True)):
            with self.assertRaises(RuntimeError):require_live_witness(child)

    def test_missing_ready_rejected(self):
        with self.assertRaises(RuntimeError):require_live_witness(self.child())


if __name__=='__main__':unittest.main()
