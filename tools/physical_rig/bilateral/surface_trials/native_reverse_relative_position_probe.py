"""Counterbalanced order of the fixed80ms relative-position diagnostic."""
from native_relative_position_probe import RelativePositionProbe
class ReverseRelativePositionProbe(RelativePositionProbe):
    OFFSETS=(0,-2,-2,0,2,2,0)
    def summary(self):return dict(super().summary(),reverse_relative_position_probe=True)
