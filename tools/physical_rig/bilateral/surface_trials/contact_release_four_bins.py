"""Offline candidate requiring four inward position bins in the 100 ms proof.

Adds motion magnitude to the original two-bin proof. Its packet coverage,
short window, interior margin, geometry and deadlines remain authoritative.
It is a trigger criterion, not a guarantee of motion at a future zero command.
"""
from contact_release_persistence import PersistentUnloadTrigger as TwoBinTrigger
from contact_release_persistence import derive_witness as derive_two_bin_witness
from contact_release_trigger import POSITION_BIN

MINIMUM_BINS=4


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
    TwoBinWitness,TwoBinBinding=derive_two_bin_witness(base)

    class FourBinWitness(TwoBinWitness):
        def __init__(self,go_time,face):
            super().__init__(go_time,face)
            self.detector=PersistentUnloadTrigger(go_time,face)

        def verify(self,event,now):
            proof=super().verify(event,now)
            if proof is not None and not enough_progress(proof['motion_persistence'],self.detector.sign):
                raise ValueError('Independent persistence lacks four inward position bins')
            return proof

    class FourBinBinding(TwoBinBinding):
        def __init__(self,go_time,face):
            super().__init__(go_time,face)
            self.witness=FourBinWitness(go_time,face)

    return FourBinWitness,FourBinBinding
