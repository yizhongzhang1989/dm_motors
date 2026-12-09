"""Observe the native activation target for80ms, without a trajectory task."""
from native_zero_speed_probe import ZeroSpeedProbe
from native_mode4_move_proof import require
class ActivationHoldProbe(ZeroSpeedProbe):
    requires_task_terminal=False
    def accept_task(self,*args,**kwargs):
        raise RuntimeError('Activation hold forbids trajectory tasks')
    def note_task_event(self,*args,**kwargs):
        raise RuntimeError('Activation hold forbids task events')
    def completed_probe(self):
        require(self.failure is None and self.fc is not None and self.fd is not None and self.coff is not None,
                'Activation hold lacks fault-free STOP/off')
        require(self.HOLD_SECONDS<=(self.fd-self.fc)*1e-9<=self.STOP_DEADLINE
                and self.enable_count==1 and self.seen_enabled and self.targets_after>=20
                and self.task_id is None and self.task_at is None and self.task_seen_at is None and self.probe_terminal is None,
                'Activation hold coverage incomplete or contaminated by task')
        return dict(completed=True,duration_s=(self.fd-self.fc)*1e-9,stationary_target=self.first_target,
                    targets_after=self.targets_after,task_used=False,physical_qualification=False)
    def summary(self):
        return dict(super().summary(),activation_hold_probe=True)
