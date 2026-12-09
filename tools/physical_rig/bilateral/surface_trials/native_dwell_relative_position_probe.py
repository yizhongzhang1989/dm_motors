"""Fixed40ms signed phases,140ms normal STOP,160ms independent deadline.
The physical bounds, magnitude, native fields and source watchdog are unchanged.
This diagnostic does not claim actual motion or force-release qualification.
"""
from native_reverse_relative_position_probe import ReverseRelativePositionProbe
from native_stream_hold_probe import audit_stream_hold
from native_mode4_move_proof import require
class DwellRelativePositionProbe(ReverseRelativePositionProbe):
    COUNT=13
    OFFSETS=(0,-2,-2,-2,-2,0,0,2,2,2,2,0,0)
    HOLD_SECONDS=.14
    STOP_DEADLINE=.16
    PHASE_GROUPS=({2,3,4,5},{6,7},{8,9,10,11},{13})
    def untasked_activation_limit(self):return self.STOP_DEADLINE
    def relative_wire_complete(self):
        return not self.relative_pending and all(any(w['sequence']in group for w in self.relative_wire)for group in self.PHASE_GROUPS)
    def completed_probe(self):
        result=super().completed_probe()
        require(self.targets_after>=60,'Dwell diagnostic lacks60 raw active targets')
        return dict(result,dwell_relative_position_probe=True)
    def summary(self):
        return dict(super().summary(),dwell_relative_position_probe=True,hold_seconds=self.HOLD_SECONDS,stop_deadline=self.STOP_DEADLINE)
def audit_dwell(rows,source,epoch,proof):
    require(proof.get('dwell_relative_position_probe')and proof['offset_bins']==list(DwellRelativePositionProbe.OFFSETS),'Wrong dwell proof')
    result=audit_stream_hold(rows,source,epoch,proof)
    require(len(result['active_output']['samples'])>=14 and result['span_s']>=.10,'Dwell active output coverage lacks14samples/100ms')
    return dict(result,dwell_relative_position_probe=True)
