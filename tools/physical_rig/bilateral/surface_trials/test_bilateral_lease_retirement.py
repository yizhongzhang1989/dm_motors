import copy
import unittest
from bilateral_lease_retirement import LeaseRetirement

EPOCH = 11611085862134630030
IDENTITIES = {a: dict(master_id=0) for a in (1, 2, 3)}


def frame(axis, ns, tx=False, status=0):
    return dict(can_id=axis if tx else 0, received_steady=ns, length=8,
                fd=False, error=False, extended=False, rtr=False,
                data=[255]*7+[253] if tx else [axis | status << 4, 128, 0, 128, 8, 0, 24, 23])


def locked():
    return dict(epoch=EPOCH, ready=False, endpoint_ready=False,
                error='Emergency STOP latched: control owner heartbeat expired; broker restart required')


class RetirementTests(unittest.TestCase):
    def new(self):
        p = LeaseRetirement(EPOCH, IDENTITIES)
        p.begin(10.)
        return p

    def supply(self, p, axes=(1, 2, 3), reverse=False):
        for a in axes:
            tx, rx = frame(a, 10_020_000_000+a, True), frame(a, 10_020_100_000+a)
            if reverse:
                p.rx(rx); p.tx(tx)
            else:
                p.tx(tx); p.rx(rx)
        p.status(locked(), 10.025)

    def test_real_raw_proof_and_out_of_order_callback_delivery(self):
        for reverse in (False, True):
            p = self.new(); self.supply(p, reverse=reverse)
            self.assertTrue(p.tick(10.026)); self.assertEqual(p.epoch, EPOCH)
            self.assertTrue(p.tick(12.)); self.assertTrue(p.report()['success'])

    def test_missing_axis_or_missing_broker_latch_cannot_pass(self):
        p = self.new(); self.supply(p, axes=(1, 2))
        self.assertFalse(p.tick(10.026)); self.assertFalse(p.tick(10.25)); self.assertIsNotNone(p.failure)
        p = self.new()
        for a in (1, 2, 3): p.tx(frame(a, 10_020_000_000, True)); p.rx(frame(a, 10_021_000_000))
        self.assertFalse(p.tick(10.03))

    def test_stale_rx_before_stop_is_not_a_disable_reply(self):
        p = self.new()
        for a in (1, 2, 3): p.rx(frame(a, 10_010_000_000)); p.tx(frame(a, 10_020_000_000, True))
        p.status(locked(), 10.025)
        self.assertFalse(p.tick(10.026))

    def test_active_tx_or_status_after_success_revokes_success(self):
        for tx in (False, True):
            p = self.new(); self.supply(p); self.assertTrue(p.tick(10.026))
            f = frame(1, 10_030_000_000, tx=tx, status=1)
            if tx: f['data'] = [0]*8; p.tx(f)
            else: p.rx(f)
            self.assertFalse(p.tick(10.031)); self.assertFalse(p.report()['success'])

    def test_no_old_or_wrong_epoch_or_other_fault_as_normal_success(self):
        for change in (dict(epoch=True), dict(epoch=EPOCH+1), dict(endpoint_ready=True),
                       dict(error='Emergency STOP latched: finite supervision duration expired'),
                       dict(error=locked()['error']+'; STOP transmission failed')):
            p = self.new(); self.supply(p)
            row = locked(); row.update(change); p.status(row, 10.03)
            self.assertFalse(p.tick(10.031))

    def test_broker_cannot_become_ready_again(self):
        p = self.new(); self.supply(p); self.assertTrue(p.tick(10.026))
        row = locked(); row['ready'] = True; p.status(row, 10.03)
        self.assertFalse(p.tick(10.031))

    def test_timeout_cannot_be_healed_by_late_evidence(self):
        p = self.new(); self.assertFalse(p.tick(10.25)); self.supply(p)
        self.assertFalse(p.tick(10.251))

    def test_pre_fence_and_unrelated_frames_do_not_count(self):
        p = self.new()
        for a in (1, 2, 3): p.tx(frame(a, 9_000_000_000, True)); p.rx(frame(a, 9_001_000_000))
        self.assertFalse(p.tick(10.03)); self.assertFalse(p.stops); self.assertFalse(p.disabled)
        for a in (1, 2, 3):
            f = frame(a, 10_020_000_000); f['can_id'] = 99; p.rx(f)
        self.assertFalse(p.disabled)

    def test_bad_identity_repeated_begin_and_regressed_clock(self):
        for epoch in (True, 0, 2**64):
            with self.assertRaises(ValueError): LeaseRetirement(epoch, IDENTITIES)
        p = self.new()
        with self.assertRaises(ValueError): p.begin(11.)
        self.assertFalse(p.tick(9.)); self.assertIsNotNone(p.failure)

    def test_malformed_and_duplicate_raw_rejected(self):
        p = self.new(); f = frame(1, 10_020_000_000); p.rx(f); p.rx(f)
        self.assertIsNotNone(p.failure)
        p = self.new(); f = frame(1, 10_020_000_000, True); f['error'] = True; p.tx(f)
        self.assertIsNotNone(p.failure)


if __name__ == '__main__':
    unittest.main(verbosity=2)
