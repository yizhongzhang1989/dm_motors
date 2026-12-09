import csv
import json
from pathlib import Path
import tempfile
import unittest

from analysis_package import Package, reference


class AnalysisPackageTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name).resolve()
        self.entry = self.root / "check.py"
        self.entry.write_text("# Test entry, never executed\n")
        self.plan = self.root / "plan.csv"
        with self.plan.open("w") as stream:
            w = csv.writer(stream)
            w.writerow(["time", "axis", "position", "velocity", "kp", "kd", "torque"])
            for i in range(13001):
                w.writerow([i * .002, 3, 1., 0., 164.5 * 500 / 4095, 1638.5 * 5 / 4095, 0.])
        self.objects = {
            "model": {"protocol": "fixture-model", "plan": reference(self.plan)},
            "measurement": {"parameters": {"stiffness": 20.}},
            "producer": {"release_protocol": "motion_triggered_unloaded26_v1",
                         "planned_duration": 26., "started": 100., "ended": 126.,
                         "success": True},
            "parent": {"c26": {"protocol": "fixture-model"},
                       "actual_parameters": {"stiffness": 20.}, "execution_complete": True},
            "monitor": {"C26": {"protocol": "fixture-model"}, "success": True},
        }
        source = Path(__file__).resolve().parent
        self.manifest = {
            "schema": 1, "root": str(self.root), "entry": reference(self.entry),
            "validator": reference(source / "analysis_package.py"),
            "trial": "offline-fixture", "model_protocol": "fixture-model",
            "source_protocol": "motion_triggered_unloaded26_v1",
            "analyzers": {
                "following_v8": reference(source / "saved_following_v8.py"),
                "applied_c_motion": reference(source / "saved_applied_c_motion.py"),
            },
        }

    def package(self):
        self.manifest["inputs"] = {}
        for key, obj in self.objects.items():
            path = self.root / (key + ".json")
            path.write_text(json.dumps(obj))
            self.manifest["inputs"][key] = reference(path)
        path = self.root / "analysis-package.json"
        path.write_text(json.dumps(self.manifest))
        return Package(self.entry, reference(path)["sha256"])

    def test_applicable_is_not_performance_or_admission(self):
        result = self.package().applicability("following_v8")
        self.assertTrue(result["analysis_applicable"])
        self.assertIsNone(result["performance_passed"])
        self.assertFalse(result["hardware_admission"])

    def test_wrong_gain_refused(self):
        text = self.plan.read_text().replace(str(164.5 * 500 / 4095),
                                             str(82.5 * 500 / 4095))
        self.plan.write_text(text)
        self.objects["model"]["plan"] = reference(self.plan)
        with self.assertRaisesRegex(ValueError, "gain contract"):
            self.package().applicability("applied_c_motion")

    def test_mixed_plan_gains_refused(self):
        text = self.plan.read_text().replace(str(164.5 * 500 / 4095),
                                             str(82.5 * 500 / 4095), 1)
        self.plan.write_text(text)
        self.objects["model"]["plan"] = reference(self.plan)
        with self.assertRaisesRegex(ValueError, "gain contract"):
            self.package().applicability("applied_c_motion")

    def test_nonzero_feedforward_refused(self):
        with self.plan.open() as stream:
            rows = list(csv.DictReader(stream))
        rows[500]["torque"] = ".1"
        with self.plan.open("w") as stream:
            w = csv.DictWriter(stream, fieldnames=rows[0].keys())
            w.writeheader()
            w.writerows(rows)
        self.objects["model"]["plan"] = reference(self.plan)
        with self.assertRaisesRegex(ValueError, "velocity/feedforward"):
            self.package().applicability("applied_c_motion")

    def test_changed_validator_refused(self):
        self.manifest["validator"]["sha256"] = "0" * 64
        with self.assertRaisesRegex(ValueError, "validator changed"):
            self.package()

    def test_truncated_interval_refused(self):
        self.objects["producer"]["ended"] = 118.44
        with self.assertRaisesRegex(ValueError, "not reached"):
            self.package().applicability("following_v8")

    def test_every_completion_source_required(self):
        for source, field in [("producer", "success"), ("parent", "execution_complete"),
                              ("monitor", "success")]:
            with self.subTest(source=source):
                self.objects[source][field] = False
                with self.assertRaisesRegex(ValueError, "incomplete trial"):
                    self.package().applicability("following_v8")
                self.objects[source][field] = True

    def test_protocol_disagreement_refused(self):
        self.objects["monitor"]["C26"]["protocol"] = "old-model"
        with self.assertRaisesRegex(ValueError, "protocol"):
            self.package().applicability("following_v8")

    def test_parameters_disagreement_refused(self):
        self.objects["parent"]["actual_parameters"]["stiffness"] = 1000.
        with self.assertRaisesRegex(ValueError, "parameters"):
            self.package().applicability("following_v8")

    def test_changed_input_refused_at_use(self):
        p = self.package()
        (self.root / "parent.json").write_text("{}")
        with self.assertRaisesRegex(ValueError, "hash changed"):
            p.applicability("following_v8")

    def test_copied_root_refused(self):
        self.manifest["root"] = str(self.root / "old-session")
        with self.assertRaisesRegex(ValueError, "ownership"):
            self.package()

    def test_symlink_entry_refused(self):
        self.package()
        alias = self.root / "alias.py"
        alias.symlink_to(self.entry)
        with self.assertRaisesRegex(ValueError, "symlink"):
            Package(alias, reference(self.root / "analysis-package.json")["sha256"])

    def test_output_cannot_escape_or_overwrite(self):
        p = self.package()
        outside = self.root.parent / (self.root.name + "-outside")
        outside.mkdir()
        self.addCleanup(outside.rmdir)
        (self.root / "escape").symlink_to(outside, target_is_directory=True)
        for path in ["../old.json", str(outside / "old.json"), "escape/old.json", "."]:
            with self.subTest(path=path), self.assertRaises(ValueError):
                p.write_result(path, {})
        p.write_result("result.json", {"original": True})
        with self.assertRaises(FileExistsError):
            p.write_result("result.json", {"original": False})
        self.assertEqual(json.loads((self.root / "result.json").read_text()), {"original": True})
        self.assertEqual(list(outside.iterdir()), [])

    def test_bad_json_does_not_create_empty_result(self):
        p = self.package()
        with self.assertRaises(ValueError):
            p.write_result("bad.json", {"value": float("nan")})
        self.assertFalse((self.root / "bad.json").exists())

    def test_unknown_analyzer_refused(self):
        with self.assertRaisesRegex(ValueError, "Unknown analyzer"):
            self.package().applicability("generic_pass")

    def test_missing_plan_row_refused(self):
        lines = self.plan.read_text().splitlines(True)
        self.plan.write_text("".join(lines[:500] + lines[501:]))
        self.objects["model"]["plan"] = reference(self.plan)
        with self.assertRaisesRegex(ValueError, "gapped plan"):
            self.package().applicability("following_v8")


if __name__ == "__main__":
    unittest.main()
