"""Per-instance withdrawal attachment to the existing C26 lifecycle proof."""
from withdrawal_supervision_bridge import WithdrawalSupervisionBridge


def derive(base, static_allowed, publication_interval, evidence_deadline):
    class GovernedC26Proof(base):
        def __init__(self, *args, withdrawal_config, **kwargs):
            super().__init__(*args, **kwargs)
            expected = withdrawal_config['expected']
            if expected['source'] != self.sources[3] or expected['epoch'] != self.bus_epoch:
                raise ValueError('C26 withdrawal source/epoch binding differs')
            self.withdrawal = WithdrawalSupervisionBridge(withdrawal_config, static_allowed,
                publication_interval, evidence_seconds=evidence_deadline(self.evidence_role))

        def withdrawal_evidence(self, method, *args):
            # A rejected active command latches trial failure. It must not be
            # misclassified as corruption of the separate disabled/raw proof.
            if self.failure is not None:
                return 'rejected'
            try:
                return getattr(self.withdrawal, method)(*args)
            except Exception as error:
                self.fail('Withdrawal exact evidence: '+str(error))
                return 'rejected'

        def target_membership(self, row, now):
            return self.withdrawal_evidence('target', row, now)

        def wire_membership(self, frame, native_codes, now):
            return self.withdrawal_evidence('wire', frame['received_steady'], native_codes, now)

        def withdrawal_bind(self, registration, now):
            expected = self.withdrawal.config['expected']
            if registration['epoch'] != self.bus_epoch or registration['source'] != self.sources[3] or \
                    registration['plan_sha256'] != expected['plan_sha256'] or \
                    registration['endpoint_ns'] != registration['start_ns']+26_000_000_000:
                raise ValueError('Withdrawal binding differs from fixed endpoint')
            self.withdrawal.bind(registration['start_ns']*1e-9, now)

        def withdrawal_raw(self, frame, epoch, now):
            # The observer's own bus RX includes all axes and register replies.
            # Keep only C compact feedback, with the same parser as the source.
            data = bytes(frame['data'])
            if frame['can_id'] != 0 or not data or data[0] & 15 != 3:
                return
            if frame['length'] != 8 or len(data) != 8 or any(frame[k] for k in
                    ('fd', 'error', 'extended', 'rtr', 'brs', 'channel')):
                raise ValueError('Withdrawal raw frame boundary')
            if data[0] == 3 and data[1] == 0 and data[2] in (0x33, 0x55, 0xaa):
                return
            self.withdrawal_evidence('raw', frame['received_steady'], data, now, epoch)

        def tick(self, now):
            self.withdrawal_evidence('poll', now)
            # The actual observation clock may advance during receipt reads.
            super().tick(self.withdrawal.read_clock())

        def preparation(self, now):
            if self.withdrawal.wires:
                return None
            return super().preparation(now)

        def report(self):
            result = super().report()
            result['withdrawal_exact_evidence'] = self.withdrawal.report()
            return result

    return GovernedC26Proof
