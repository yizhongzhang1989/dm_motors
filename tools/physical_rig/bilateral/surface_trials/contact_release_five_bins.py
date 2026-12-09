"""Offline candidate requiring five inward position bins in the 100 ms proof.

Adds motion magnitude to the original two-bin proof. Its packet coverage,
short window, interior margin, geometry and deadlines remain authoritative.
One-bin event reserve supplements the retained actual-zero four-bin check.
It does not guarantee future motion or extend any deadline.
"""
from contact_release_persistence import PersistentUnloadTrigger as TwoBinTrigger
from contact_release_trigger import POSITION_BIN

MINIMUM_BINS=5


def enough_progress(proof,sign):
    return all((sign if axis!=3 else -sign)*proof[str(axis)]['delta_mrad']/1000
               >= MINIMUM_BINS*POSITION_BIN-1e-8 for axis in (1,2,3))


class PersistentUnloadTrigger(TwoBinTrigger):
    def observe(self,observation):
        candidate=super().observe(observation)
        if candidate is None or not self.persistence_enabled:return candidate
        if not enough_progress(self.persistence_proof,self.sign):
            self.event=None
            self.persistence_proof=None
            return None
        return candidate


def derive_witness(base):
    from contact_release_persistence import derive_witness as derive_two_bin_witness
    TwoBinWitness,TwoBinBinding=derive_two_bin_witness(base)

    class FiveBinWitness(TwoBinWitness):
        def __init__(self,go_time,face):
            super().__init__(go_time,face)
            self.detector=PersistentUnloadTrigger(go_time,face)

        def verify(self,event,now):
            proof=super().verify(event,now)
            if proof is not None and not enough_progress(proof['motion_persistence'],self.detector.sign):
                raise ValueError('Independent persistence lacks five inward position bins')
            return proof

    class FiveBinBinding(TwoBinBinding):
        def __init__(self,go_time,face):
            super().__init__(go_time,face)
            self.witness=FiveBinWitness(go_time,face)

    return FiveBinWitness,FiveBinBinding
