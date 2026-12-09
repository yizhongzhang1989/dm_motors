"""Review finite disabled IO captures without importing or commanding hardware."""
from pathlib import Path
import argparse
import collections
import gzip
import hashlib
import json
import time

import numpy as np


def ref(path):
    path = Path(path)
    return {"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def percentiles(values):
    return {name: float(np.quantile(values, q)) for name, q in
            (("median", .5), ("p99", .99), ("maximum", 1))}


def gap_summary(rows):
    result = {}
    for axis in (1, 2, 3):
        selected = rows[(rows[:, 1] == 4) & (rows[:, 6] == 0) &
                        ((rows[:, 9] & 15) == axis)]
        ns = np.sort(selected[:, 7])
        assert len(ns) >= 2
        gaps = np.diff(ns).astype(float) / 1e6
        i = int(np.argmax(gaps))
        result[str(axis)] = dict(samples=len(ns), gap_ms=percentiles(gaps),
                                 gaps_ge6ms=int(sum(gaps >= 6)),
                                 gaps_ge20ms=int(sum(gaps >= 20)),
                                 maximum_interval_ns=[int(ns[i]), int(ns[i + 1])])
    return result


def review(directory, suffix):
    binary = directory / f"physical-trace{suffix}.bin"
    record = directory / ("CAPTURE002-RESULT.json" if suffix else "CAPTURE-RESULT.json")
    capture = json.loads(record.read_text())
    data = np.fromfile(binary, dtype="<u8")
    assert len(data) >= 10 and (len(data) - 10) % 10 == 0
    h = list(map(int, data[:10]))
    rows = data[10:].reshape(-1, 10)
    assert h[:3] == [0x3235364f49594c42, 1, 80]
    assert h[3] == h[4] == len(rows) and h[5] == h[6] == 0
    assert h[7] < h[8] <= h[7] + 45_000_000_000 and h[9] >= h[7]
    assert np.array_equal(rows[:, 0], np.arange(1, len(rows) + 1))
    assert np.all((rows[:, 1] >= 1) & (rows[:, 1] <= 7))
    assert np.all(rows[:, 3] >= rows[:, 2]) and np.all(rows[:, 5] >= rows[:, 4])
    assert np.all(rows[:, 2] >= h[7]) and np.all(rows[:, 3] <= h[8])
    wire_ref = capture["wire"]
    assert ref(wire_ref["path"]) == wire_ref
    with gzip.open(wire_ref["path"], "rt") as f:
        wire = [json.loads(line) for line in f]
    rx = [r for r in wire if r["kind"] == "RX"]
    index = collections.Counter((int(r[6]), int(r[7]), int(r[9]))
                                for r in rows if r[1] == 4)
    for r in rx:
        key = (r["id"], r["ns"], int.from_bytes(bytes.fromhex(r["data"]), "little"))
        assert index[key] == 1, ("Unmatched or duplicate raw observation", key)
        index[key] -= 1
        assert r["at"] >= r["ns"]
        assert bytes.fromhex(r["data"])[0] >> 4 == 0
    # The result's finished field is after cleanup and a full fresh() call.
    # It is NOT the assertion instant. Use the last raw acquisition retained
    # by the observer for partial-window statistics; retain the full trace too.
    start = round(capture["first_ready"] * 1e9)
    end = max(r["ns"] for r in rx)
    assert start < end
    selected = rows[(rows[:, 2] >= start) & (rows[:, 3] <= end)]
    all_dispatch = rows[(rows[:, 1] == 4) & (rows[:, 7] >= start) & (rows[:, 7] <= end)]
    assert np.all((all_dispatch[:, 9] & 255) >> 4 == 0)
    spans = {}
    for kind, name in enumerate(("tick", "receive", "send", "dispatch",
                                 "drain_transmit", "client_publish", "status"), 1):
        r = selected[selected[:, 1] == kind]
        wall = (r[:, 3] - r[:, 2]).astype(float) / 1e6
        cpu = (r[:, 5] - r[:, 4]).astype(float) / 1e6
        i = int(np.argmax(wall))
        spans[name] = dict(count=len(r), wall_ms=percentiles(wall),
                           cpu_ms=percentiles(cpu),
                           longest=dict(sequence=int(r[i, 0]), begin_ns=int(r[i, 2]),
                                        end_ns=int(r[i, 3]), wall_ms=float(wall[i]),
                                        cpu_ms=float(cpu[i])))
    last_status = capture["statuses"][-1]
    assert all(s["value"]["ready"] and s["value"]["all_quiet"] and
               s["value"]["observer_dropped"] == 0 for s in capture["statuses"])
    return dict(binary=ref(binary), capture=ref(record),
                header=dict(zip(("magic", "version", "row_bytes", "used", "seen",
                                 "dropped", "clock_errors", "started_ns", "deadline_ns",
                                 "dumped_ns"), h)),
                recording_integrity_passed=True, planned_capture_passed=capture["passed"],
                planned_duration_s=35, partial_start_ns=start, partial_end_ns=end,
                partial_duration_s=(end - start) / 1e9,
                assertion_time_recorded=False, cleanup_finished=capture["finished"],
                failure=capture["problem"], raw_receive_joins=len(rx),
                observer_delivery_ms=percentiles(np.array([r["at"] - r["ns"] for r in rx]) / 1e6),
                last_observer_arrival_ns=max(r["at"] for r in wire),
                last_status_arrival=last_status["at"],
                span_statistics=spans, partial_disabled_rx=gap_summary(all_dispatch),
                full_lifecycle_rx=gap_summary(rows),
                full_lifecycle_scope="Includes startup/registration, query-rate transitions and shutdown; not steady operation.",
                motor_publishers=capture["motor_publishers"], motor_requests=capture["motor_requests"],
                motion_trials=capture["motion_trials"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = dict(at=time.monotonic(), source=ref(__file__),
                  captures=[review(args.directory, suffix) for suffix in ("", "002")],
                  performance_qualification=False, hardware_motion_calls=0,
                  limitations=[
                      "Neither planned35s observer capture completed; both failures retained.",
                      "RX frame_ns is the original user-space parser timestamp, not device or kernel arrival.",
                      "Nested spans must not be added. Wall minus threadCPU cannot distinguish preemption from syscall blocking.",
                      "Disabled query traffic does not reproduce loaded control traffic or identify AB559's6.279ms cause.",
                      "No third disabled capture, changed guard, or active command is authorized by this review."])
    with args.output.open("x") as f:
        json.dump(result, f, indent=2, allow_nan=False)
    print(json.dumps(dict(output=ref(args.output),
                          captures=[dict(duration_s=c["partial_duration_s"], joins=c["raw_receive_joins"],
                                         C_max_gap_ms=c["partial_disabled_rx"]["3"]["gap_ms"]["maximum"],
                                         planned_capture_passed=c["planned_capture_passed"])
                                    for c in result["captures"]])))


if __name__ == "__main__":
    main()
