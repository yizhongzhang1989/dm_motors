#!/usr/bin/env python3
"""Compare driven motion, free release and a virtual B wall with the measured plant."""
import argparse
import copy
import json
import math
from pathlib import Path
import subprocess

import numpy as np
import yaml

from run_fixture import REPO, event_metrics, geometry, sha


def metrics(trace, case, wall):
    data = np.genfromtxt(trace, delimiter=",", names=True)
    if data.size < 2 or not all(np.isfinite(data[key]).all() for key in data.dtype.names):
        raise ValueError(f"Incomplete or nonfinite trace: {trace}")
    tail = data["time"] >= data["time"][-1] - .4
    result = dict(
        peak_speed=max(float(abs(data[f"v_truth{i}"]).max()) for i in (1, 2, 3)),
        tail_speed_rms=max(float(np.sqrt(np.mean(data[f"v_truth{i}"][tail] ** 2))) for i in (1, 2, 3)),
        peak_relative_error=float(abs(data["relative_error"]).max()),
        peak_a_shaft_torque=float(abs(data["coupling_torque1"]).max()),
        headroom_clipped_fraction=float(data["headroom_clipped"].mean()),
        events=event_metrics(Path(str(trace) + ".events.csv"), case))
    if not result["events"]["audit_passed"]:
        raise ValueError(f"CAN timing audit failed: {trace}")
    if wall is not None:
        contact = data["q_truth2"] < wall
        static = contact & (abs(data["v_truth1"]) < .02) & (abs(data["coupling_torque1"]) > .2)
        displacement = data["q_truth1"] - data["q_truth1"][0]
        static &= abs(displacement) > 1e-6
        result.update(contact_samples=int(contact.sum()), static_contact_samples=int(static.sum()))
        if static.any():
            result["apparent_a_stiffness"] = float(np.median(abs(
                data["coupling_torque1"][static] / displacement[static])))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--models", type=Path, default=REPO / "config/measured_motor_models.yaml")
    parser.add_argument("--friction-condition", type=Path,
                        help="Explicit measured sliding-friction condition for the coupled rig")
    parser.add_argument("--ac-dynamics", type=Path,
                        help="Optional measured preloaded A/C linearization; not an unloaded shaft model")
    parser.add_argument("--controller-config", type=Path, default=REPO / "config/bilateral_physical_rig.yaml")
    parser.add_argument("--calibration-file", type=Path,
                        default=REPO / "config/bilateral_optimized_parameters_20261104.yaml")
    parser.add_argument("--calibration-namespace", default="bilateral_optimized_simulation")
    parser.add_argument("--stiffness", type=float, nargs="+", default=[50, 100, 150, 200, 300, 400, 600, 800])
    parser.add_argument("--damping", type=float, nargs="+", default=[.4975, 1, 1.5, 2, 2.4])
    parser.add_argument("--fraction", type=float, nargs="+", default=[0, .6])
    parser.add_argument("--scenarios", nargs="+", choices=["trajectory", "release", "wall"],
                        default=["trajectory", "release", "wall"])
    args = parser.parse_args()
    for key in ("binary", "output", "models", "controller_config", "calibration_file"):
        setattr(args, key, getattr(args, key).expanduser().resolve())
    if args.output == REPO or REPO in args.output.parents:
        parser.error("Keep traces outside the repository")
    if args.output.exists() and any(args.output.iterdir()):
        parser.error("Output directory must be empty")
    if any(not math.isfinite(x) or x < 0 for x in args.stiffness + args.damping + args.fraction):
        parser.error("Gains and fractions must be finite and nonnegative")
    if any(x > 1 for x in args.fraction):
        parser.error("Friction fractions must be in [0,1]")
    config = yaml.safe_load(args.controller_config.read_text())
    settings = config["packages"]["dm_motor_bilateral_control"]["nodes"]["bilateral_control_node"]
    if settings["control_mode"] != "differential_torque" or settings.get("coupling_mode", "bilateral") != "bilateral":
        parser.error("This matrix exercises bilateral differential-torque coupling")
    if any(2 * x + settings["local_damping"] > 5 for x in args.damping):
        parser.error("Native Kd = 2*coupling_damping + local_damping must be <=5")
    models = yaml.safe_load(args.models.read_text())
    if args.friction_condition:
        from friction_condition import apply_friction_condition
        args.friction_condition = args.friction_condition.expanduser().resolve()
        models = apply_friction_condition(models, args.friction_condition)
    if args.ac_dynamics:
        args.ac_dynamics = args.ac_dynamics.expanduser().resolve()
        dynamics = yaml.safe_load(args.ac_dynamics.read_text())
        if dynamics.get("status") != "measured_effective_preloaded_response":
            parser.error("A/C dynamics must explicitly identify the preloaded response scope")
        overrides = dynamics["simulation_overrides"]
        if set(overrides["motors"]) != {"motor_1", "motor_3"} or set(overrides["couplings"]) != {"ac"}:
            parser.error("A/C linearization must cover exactly motor_1, motor_3 and their ac coupling")
        for key, parameters in overrides["motors"].items():
            models["motors"][key]["parameters"].update(parameters)
            assumptions = set(dynamics.get("assumed_motor_parameters", [])) & parameters.keys()
            models["motors"][key]["evidence"]["preloaded_dynamics"] = dict(
                parameters=[name for name in parameters if name not in assumptions],
                status="measured", source=str(args.ac_dynamics),
                note="Effective parameters identified with the preloaded A/C linearization")
            if assumptions:
                models["motors"][key]["evidence"]["preloaded_model_form"] = dict(
                    parameters=sorted(assumptions), status="assumed", source=str(args.ac_dynamics))
        models["couplings"]["ac"].update(overrides["couplings"]["ac"])
        models["couplings"]["ac"]["evidence"] = dict(
            preloaded_dynamics=dict(parameters=["stiffness", "damping"], status="measured",
                source=str(args.ac_dynamics), note="Local preloaded linearization; reversals are extrapolation"),
            engaged_contact=dict(parameters=["half_gap"], status="assumed",
                source=str(args.ac_dynamics), note="Zero gap describes the already engaged local model"))
    args.output.mkdir(parents=True, exist_ok=True)
    manifest = dict(inputs={key: dict(path=str(getattr(args, key)), sha256=sha(getattr(args, key)))
                           for key in ("binary", "models", "controller_config", "calibration_file")},
        script_sha256=sha(__file__), source_hashes_are_build_provenance=False,
        scope="Offline exploration, not hardware qualification. Wall stiffness/damping are assumed. "
              "Release residual and apparent static stiffness must be assessed separately; "
              "no automatic stability claim is made.", results=[])
    if args.ac_dynamics:
        manifest["inputs"]["ac_dynamics"] = dict(path=str(args.ac_dynamics), sha256=sha(args.ac_dynamics))
        manifest["scope"] += " A/C preloaded linearization is an explicit sensitivity case; unloaded use is extrapolation."
    if args.friction_condition:
        manifest['inputs']['friction_condition'] = dict(path=str(args.friction_condition), sha256=sha(args.friction_condition))
        manifest['scope'] += ' Friction is conditional on the explicit measured rig state; individual A/C split remains assumed.'
    common = dict(speed=.3, position_feedback_mode="synchronized", c_velocity_bandwidth=40.,
        calibration_file=str(args.calibration_file),
        calibration_namespace=args.calibration_namespace, local_damping=settings["local_damping"],
        spring_high_frequency_ratio=settings.get("spring_high_frequency_ratio", 1.),
        spring_transition_time=settings.get("spring_transition_time", .04),
        friction_torque_limit=settings["friction_torque_limit"],
        extra_viscous_1=settings["extra_viscous_a"], extra_viscous_2=settings["extra_viscous_b"],
        extra_viscous_velocity_limit=settings["extra_viscous_velocity_limit"])
    for scenario in dict.fromkeys(args.scenarios):
        model = copy.deepcopy(models)
        wall = None
        if scenario == "wall":
            wall = geometry(common["speed"])["distance"] / 2
            model["motors"]["motor_2"]["parameters"].update(
                lower_limit=wall, contact_stiffness=20000., contact_damping=2.)
        model_path = args.output / f"{scenario}-models.yaml"
        model_path.write_text(yaml.safe_dump(model, sort_keys=False))
        for stiffness in args.stiffness:
            for damping in args.damping:
                for fraction in args.fraction:
                    case = dict(common, stiffness=stiffness, coupling_damping=damping, friction_fraction=fraction)
                    case.update(dict(duration=5., scenario="touch", probe_torque=.7,
                                     probe_start=.5, probe_duration=.08) if scenario == "release" else dict(duration=3.25))
                    name = f"{scenario}-K{stiffness:g}-D{damping:g}-f{fraction:g}"
                    case_path, trace = args.output / f"{name}.json", args.output / f"{name}.csv"
                    case_path.write_text(json.dumps(case, indent=2) + "\n")
                    command = [str(args.binary), str(model_path), str(case_path), str(trace)]
                    run = subprocess.run(command, capture_output=True, text=True, timeout=30)
                    record = dict(name=name, scenario=scenario, case=case, command=command,
                                  model_sha256=sha(model_path), case_sha256=sha(case_path),
                                  returncode=run.returncode, stderr=run.stderr)
                    if run.returncode == 0:
                        record["metrics"] = metrics(trace, case, wall)
                    manifest["results"].append(record)
                    (args.output / "RESULTS.json").write_text(json.dumps(manifest, indent=2) + "\n")
                    if run.returncode:
                        raise RuntimeError(f"Fixture failed: {name}: {run.stderr}")
                    print(name, json.dumps(record["metrics"]), flush=True)


if __name__ == "__main__":
    main()
