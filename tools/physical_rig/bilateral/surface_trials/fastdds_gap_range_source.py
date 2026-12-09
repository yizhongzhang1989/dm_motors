"""Derive a range-aware helper from the pinned upstream Fast DDS 2.6.12 source.

This creates candidate sources only; it never installs a library or restarts ROS.
"""
from pathlib import Path
import hashlib


def create_candidate(upstream: Path, destination: Path):
    header = (upstream / "RTPSGapBuilder.hpp").read_text()
    implementation = (upstream / "RTPSGapBuilder.cpp").read_text()
    # Keep upstream copyright/license and all original scalar behavior intact.
    assert header.count("class RTPSGapBuilder") == 1
    assert implementation.count("bool RTPSGapBuilder::add(") == 1
    destination.mkdir(parents=True, exist_ok=False)
    header = header.replace("RTPSGapBuilder", "BoundedRTPSGapBuilder")
    header = header.replace("RTPSGAPBUILDER_HPP", "BOUNDED_RTPSGAPBUILDER_HPP")
    marker = "private:\n"
    assert header.count(marker) == 1
    header = header.replace(marker, """    // Same GAP messages as increasing scalar add calls over [first, last).
    // At most one existing 256-bit bitmap is filled before the contiguous
    // remainder can advance its base in one operation.
    bool add_range(SequenceNumber_t first, const SequenceNumber_t& last);

private:
""")
    implementation = implementation.replace("RTPSGapBuilder", "BoundedRTPSGapBuilder")
    marker = "} // namespace rtps"
    assert implementation.count(marker) == 1
    implementation = implementation.replace(marker, """bool BoundedRTPSGapBuilder::add_range(
        SequenceNumber_t first,
        const SequenceNumber_t& last)
{
    bool ok = true;
    while (first < last)
    {
        if (!is_gap_pending_)
        {
            is_gap_pending_ = true;
            initial_sequence_ = first;
            gap_bitmap_.base(last);
            return ok;
        }
        if (gap_bitmap_.empty() && first == gap_bitmap_.base())
        {
            gap_bitmap_.base(last);
            return ok;
        }
        ok = add(first) && ok;
        ++first;
    }
    return ok;
}

} // namespace rtps""")
    (destination / "BoundedRTPSGapBuilder.hpp").write_text(header)
    (destination / "BoundedRTPSGapBuilder.cpp").write_text(implementation)
    return {
        p.name: hashlib.sha256(p.read_bytes()).hexdigest()
        for p in destination.iterdir()
    }
