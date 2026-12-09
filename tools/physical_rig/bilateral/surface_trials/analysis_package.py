"""Read-only input applicability and owned result paths for saved trial analysis.

This is not hardware admission or a performance evaluator. Existing raw,
coverage, ownership and measurement checks remain required by each analyzer.
Only write_result writes, using exclusive creation under the entry directory.
Legacy scripts that perform their own I/O are not sandboxed by this helper.
"""
import csv
import hashlib
import json
import math
import os
from pathlib import Path


ANALYZERS = {
    "held_prefix": {
        "sha256": "899b3f68fede9a25ee139a1ed8290e70f41626a4de6fad98145278f9e4da68ed",
        "codes": None, "completion": False, "minimum_end": 14.52,
    },
    "following_v8": {
        "sha256": "761c5fac761dcafc5557ecdb9ae2026fbb5a85daa04553f42e609c734cf7b60c",
        "codes": None, "completion": True, "minimum_end": 26.,
    },
    "applied_c_motion": {
        "sha256": "0de9f05ec4f78f6ff987b9970ce6ea479f2b595c4fa6fd68376c44d0ac4f2879",
        "codes": (164, 1638), "completion": True, "minimum_end": 26.,
    },
}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def reference(path):
    p = Path(path).resolve(strict=True)
    require(p.is_file(), "Reference is not a regular file")
    return {"path": str(p), "sha256": hashlib.sha256(p.read_bytes()).hexdigest()}


def checked_reference(item):
    require(type(item) is dict and set(item) == {"path", "sha256"},
            "Malformed file reference")
    require(reference(item["path"]) == item, "Input path or hash changed")
    return Path(item["path"])


def owned_path(root, relative):
    p = Path(relative)
    require(not p.is_absolute() and ".." not in p.parts and bool(p.parts),
            "Only a relative path inside this package is allowed")
    root = Path(root).resolve(strict=True)
    result = (root / p).resolve()
    require(result != root and result.is_relative_to(root),
            "Result path escapes the entry directory")
    return result


class Package:
    def __init__(self, entry, manifest_sha256):
        entry = Path(entry)
        require(entry.is_absolute() and entry == entry.resolve(strict=True),
                "Entry path must be canonical, without symlink aliases")
        self.root = entry.parent
        path = self.root / "analysis-package.json"
        require(reference(path)["sha256"] == manifest_sha256,
                "Package manifest hash changed")
        self.manifest = json.loads(path.read_text())
        m = self.manifest
        require(m["schema"] == 1 and m["root"] == str(self.root) and
                m["entry"] == reference(entry), "Copied or stale package ownership")
        require(m["validator"] == reference(__file__),
                "Package applicability validator changed")
        require(type(m["trial"]) is str and bool(m["trial"]), "Missing trial identity")
        self.inputs = {k: checked_reference(v) for k, v in m["inputs"].items()}

    def read(self, key):
        # Recheck at use; it is still the analyzer's job to bind actual data.
        return json.loads(checked_reference(self.manifest["inputs"][key]).read_text())

    def applicability(self, analyzer):
        require(analyzer in ANALYZERS, "Unknown analyzer contract")
        contract = ANALYZERS[analyzer]
        m = self.manifest
        require(analyzer in m["analyzers"], "Analyzer not selected for this package")
        helper = m["analyzers"][analyzer]
        checked_reference(helper)
        require(helper["sha256"] == contract["sha256"],
                "Analyzer implementation differs from its fixed contract")
        measurement = self.read("measurement")
        if analyzer == "held_prefix":
            require(helper == measurement["held_assessment"],
                    "Held evaluator differs from the predeclared measurement plan")
            require(measurement["plateau_windows"] == [[11.5, 14.5]] and
                    measurement["contact_hold_window"] == [11.5, 14.5],
                    "Unsupported held-window protocol")
            checked_reference(measurement["held_observation_contract"])
        model, producer = self.read("model"), self.read("producer")
        parent, monitor = self.read("parent"), self.read("monitor")
        require(model["protocol"] == m["model_protocol"] and
                parent["c26"]["protocol"] == monitor["C26"]["protocol"] ==
                model["protocol"] and
                producer["release_protocol"] == m["source_protocol"] ==
                "motion_triggered_unloaded26_v1",
                "Source or selected model protocol differs")
        require(producer["planned_duration"] == 26., "Unsupported source duration")
        require(all(parent["actual_parameters"].get(k) == v
                    for k, v in measurement["parameters"].items()),
                "Actual controller parameters differ from measurement plan")
        start, end = producer["started"], producer["ended"]
        require(type(start) in (float, int) and type(end) in (float, int) and
                math.isfinite(start) and math.isfinite(end) and
                start > 0 and end - start >= contract["minimum_end"],
                "Required analysis interval was not reached")
        if contract["completion"]:
            require(producer["success"] is True and parent["execution_complete"] is True
                    and monitor["success"] is True, "Full-cycle analyzer on incomplete trial")
        plan = checked_reference(model["plan"])
        # Check the whole selected plan, not a copied P_CODE label or one row.
        codes, input_codes, count, previous = set(), set(), 0, None
        with plan.open() as stream:
            for row in csv.DictReader(stream):
                t, p, v, kp, kd, ff = (float(row[k]) for k in
                                      ("time", "position", "velocity", "kp", "kd", "torque"))
                require(all(math.isfinite(x) for x in (t, p, v, kp, kd, ff)) and
                        row["axis"] == "3" and 0 <= t <= 26. and
                        abs(p) <= 12.5 and abs(v) <= 50 and abs(ff) <= 10 and
                        0 <= kp <= 500 and 0 <= kd <= 5, "Invalid C plan row")
                require((previous is None and t == 0.) or
                        (previous is not None and 0 < t - previous <= .00200000001),
                        "Missing, reordered or gapped plan")
                codes.add((int(kp * 4095 / 500), int(kd * 4095 / 5)))
                input_codes.add((int((v + 50) * 4095 / 100), int((ff + 10) * 4095 / 20)))
                count, previous = count + 1, t
        require(count == 13001 and previous == 26., "Incomplete declared plan")
        if contract["codes"] is not None:
            require(codes == {contract["codes"]},
                    "Analyzer gain contract differs from actual declared plan")
            require(input_codes == {(2047, 2047)},
                    "Analyzer velocity/feedforward contract differs")
        return {
            "trial": m["trial"], "analyzer": analyzer, "analysis_applicable": True,
            "source_gain_codes": sorted(codes), "plan_rows": count,
            "recorded_source_duration": end - start,
            "performance_passed": None, "hardware_admission": False,
            "scope": "Applicability only; independent raw and coverage checks still required.",
        }

    def write_result(self, relative, result):
        path = owned_path(self.root, relative)
        # Serialize first. A bad value must not leave a partial/empty result.
        data = (json.dumps(result, indent=2, allow_nan=False) + "\n").encode()
        flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW
        fd = os.open(path, flags, 0o600)
        with os.fdopen(fd, "wb") as stream:
            stream.write(data)
        return reference(path)
