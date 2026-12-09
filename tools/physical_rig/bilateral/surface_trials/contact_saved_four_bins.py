"""Additional saved four-bin magnitude check after original raw event proofs."""
from contact_saved_persistence import derive as derive_two_bin_saved
from contact_release_trigger import POSITION_BIN


def derive(base_moving_event):
    original=derive_two_bin_saved(base_moving_event)

    def moving_event(parent,monitor,producer,feedback,events,face):
        result=original(parent,monitor,producer,feedback,events,face)
        sign=1 if face=='lower' else -1
        for axis in (1,2,3):
            delta=result['raw_motion_persistence'][str(axis)]['delta_mrad']/1000
            if (sign if axis!=3 else -sign)*delta<4*POSITION_BIN-1e-8:
                raise ValueError('Saved persistence: four inward position bins absent')
        return result
    return moving_event
