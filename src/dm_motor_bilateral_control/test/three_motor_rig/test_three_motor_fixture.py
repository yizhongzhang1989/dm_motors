"""One short physical regression; the six-case matrix remains an explicit run."""
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest
import yaml

from run_fixture import REPO, event_metrics, load_profile

RUNNER = Path(__file__).with_name("run_fixture.py")


def test_c_torque_probe_uses_motor_command_and_complete_neutral_observation(tmp_path):
    binary = os.environ.get("DM_THREE_MOTOR_FIXTURE")
    if not binary:
        pytest.skip("DM_THREE_MOTOR_FIXTURE must identify the offline fixture")
    _, registry, namespace = load_profile(REPO / "config/bilateral_optimized_simulation_20261104.yaml")
    case = dict(calibration_file=str(registry), calibration_namespace=namespace,
                scenario="c_torque_probe", c_kp=0., c_kd=0.,
                c_torque_amplitude=.8, stiffness=75., coupling_damping=.65,
                trace_rate=500, duration=7.45)
    case_path, trace_path = tmp_path / "force.json", tmp_path / "force.csv"
    def run():
        case_path.write_text(json.dumps(case))
        return subprocess.run([binary, str(REPO / "config/measured_motor_models.yaml"),
                               str(case_path), str(trace_path)],
                              capture_output=True, text=True, timeout=30)
    result = run()
    assert result.returncode == 0, result.stderr
    data = np.genfromtxt(trace_path, delimiter=",", names=True)
    active = data["time"] > .02
    assert np.all(data["command_kp3"][active] == 0)
    assert np.all(data["command_kd3"][active] == 0)
    assert np.all(data["probe_torque3"] == 0)
    np.testing.assert_allclose(data["external_torque3"], data["coupling_torque3"], atol=1e-10)
    assert np.max(data["command_t3"]) == pytest.approx(.8, abs=.006)
    assert np.min(data["command_t3"]) == pytest.approx(-.8, abs=.006)
    assert np.ptp(data["q_truth3"]) > .01
    assert data["time"][-1] >= 7.448
    neutral = data["time"] > 2.41
    assert np.max(abs(data["command_t3"][neutral])) < .005
    for override in [dict(c_torque_amplitude=1.21), dict(c_kp=1.), dict(duration=7.4)]:
        original = dict(case)
        case.update(override)
        assert run().returncode != 0
        case = original


def test_friction_condition_reaches_physics_without_relabeling_the_ac_split(tmp_path):
    binary = os.environ.get("DM_THREE_MOTOR_FIXTURE")
    if not binary:
        pytest.skip("DM_THREE_MOTOR_FIXTURE must identify the offline fixture")
    from friction_condition import apply_friction_condition
    baseline_path = REPO / "config/measured_motor_models.yaml"
    baseline_bytes = baseline_path.read_bytes()
    baseline = yaml.safe_load(baseline_bytes)
    condition_path = REPO / "config/rig_friction_condition_20261109.yaml"
    condition = yaml.safe_load(condition_path.read_text())
    output = tmp_path / "condition"
    run = subprocess.run([sys.executable, str(RUNNER), '--binary', binary,
                          '--output', str(output), '--speed', '6', '--fraction', '0',
                          '--friction-condition', str(condition_path)],
                         capture_output=True, text=True, timeout=30)
    assert run.returncode == 0, run.stderr
    models = json.loads((output / 'MODELS.json').read_text())
    result = json.loads((output / 'RESULTS.json').read_text())[0]
    assert result['metrics']['audit_passed']
    data = np.genfromtxt(output/(result['name']+'.csv'), delimiter=',', names=True)
    steady = (data['time'] >= .95) & (data['time'] <= 1.15)
    for axis in (1, 2, 3):
        model = models['motors'][f'motor_{axis}']
        p = model['parameters']
        velocity = data[f'v_truth{axis}'][steady]
        assert np.min(abs(velocity)) > 3.
        expected = -(p['coulomb_friction']*np.sign(velocity) + p['viscous_friction']*
                     p['viscous_saturation_velocity']*np.tanh(velocity/p['viscous_saturation_velocity']))
        np.testing.assert_allclose(data[f'plant_friction{axis}'][steady], expected, atol=2e-4)
        evidence = model['evidence']['operating_condition_friction']
        assert evidence['status'] == ('measured' if axis == 2 else 'assumed')
        for name, entry in model['evidence'].items():
            if name != 'operating_condition_friction':
                assert not set(entry['parameters']).intersection(condition['simulation_overrides'][f'motor_{axis}'])
        assert model['prior_friction_evidence']
        assert p['inertia'] == baseline['motors'][f'motor_{axis}']['parameters']['inertia']
    assert baseline_path.read_bytes() == baseline_bytes
    assert models['couplings'] == baseline['couplings']
    assert 'friction_condition' in json.loads((output/'MANIFEST.json').read_text())
    invalid = tmp_path/'invalid.yaml'
    for bad in (float('nan'), -.01, True):
        condition['simulation_overrides']['motor_2']['viscous_friction'] = bad
        invalid.write_text(yaml.safe_dump(condition))
        with pytest.raises(ValueError, match='finite nonnegative'):
            apply_friction_condition(baseline, invalid)


def test_shared_measured_shaft_reaches_physics_and_only_explicit_overrides_win(tmp_path):
    binary = os.environ.get("DM_THREE_MOTOR_FIXTURE")
    if not binary:
        pytest.skip("DM_THREE_MOTOR_FIXTURE must identify the CMake-built offline fixture")
    model = yaml.safe_load((REPO / "config/measured_motor_models.yaml").read_text())
    shaft = model["couplings"]["ac"]
    for override in (None, shaft["stiffness"] * 1.5):
        output = tmp_path / ("measured" if override is None else "explicit")
        command = [sys.executable, str(RUNNER), "--binary", str(Path(binary).resolve()),
                   "--output", str(output), "--speed", ".3", "--fraction", "0"]
        if override is not None:
            command += ["--shaft-stiffness", str(override)]
        run = subprocess.run(command, capture_output=True, text=True, timeout=30)
        assert run.returncode == 0, run.stderr
        assert json.loads((output / "MODELS.json").read_text()) == model
        result = json.loads((output / "RESULTS.json").read_text())[0]
        assert ("shaft_stiffness" in result["case"]) == (override is not None)
        data = np.genfromtxt(output / (result["name"] + ".csv"), delimiter=",", names=True)
        extension = data["coupling_extension"]
        contact = abs(data["coupling_delta"]) > shaft["half_gap"]
        torque = -(shaft["stiffness"] if override is None else override) * extension - (
            contact * shaft["damping"] * (data["v_truth1"] + data["v_truth3"]))
        assert np.max(abs(torque)) > .1
        np.testing.assert_allclose(data["coupling_torque1"], torque, atol=1e-10)
        np.testing.assert_allclose(data["coupling_torque3"], torque, atol=1e-10)


def test_three_motor_fixture(tmp_path):
    binary = os.environ.get("DM_THREE_MOTOR_FIXTURE")
    if not binary:
        pytest.skip("DM_THREE_MOTOR_FIXTURE must identify the CMake-built offline fixture")
    wrap = subprocess.run([str(Path(binary).resolve()), "--test-feedback-wrap"],
                          capture_output=True, text=True, timeout=10)
    assert wrap.returncode == 0, wrap.stderr
    assert "Production Bus bidirectional wrap checks=" in wrap.stdout
    batches = subprocess.run([str(Path(binary).resolve()), "--test-feedback-rx"],
                             capture_output=True, text=True, timeout=10)
    assert batches.returncode == 0, batches.stderr
    assert "original payloads/counts retained" in batches.stdout
    output = tmp_path / "three motor output"
    models, _, _ = load_profile(REPO / "config/bilateral_optimized_simulation_20261104.yaml")
    # Distinct C friction proves its model is used, while all three still move physically.
    models["motor_3"] = dict(models["motor_1"], coulomb_friction=.23, static_friction=.28)
    model_path = tmp_path / "independent motor models.json"
    model_path.write_text(json.dumps(models))
    # A different cwd and an unavailable compiler verify --binary's independent path.
    command = [sys.executable, str(RUNNER), "--binary", str(Path(binary).resolve()),
               "--cxx", "compiler-must-not-be-invoked", "--output", str(output),
               "--speed", ".3", "--fraction", ".6", "--models", str(model_path),
               "--stiffness", "45", "--coupling-damping", ".4", "--local-damping", ".01",
               "--friction-torque-limit", ".04"]
    child = subprocess.run(command, cwd=tmp_path, capture_output=True, text=True, timeout=30)
    (tmp_path / "RUN.json").write_text(json.dumps(dict(command=command,
        returncode=child.returncode, stdout=child.stdout, stderr=child.stderr), indent=2) + "\n")
    assert child.returncode == 0, child.stderr
    rows = json.loads((output / "RESULTS.json").read_text())
    assert len(rows) == 1
    result = rows[0]["metrics"]
    assert result["audit_passed"]
    assert result["headroom_clipped_rows"] == 0
    assert max(abs(v) for v in result["end_speed"].values()) < .02
    for phase, direction in (("positive", 1), ("negative", -1)):
        steady = result[phase]
        assert .2 < direction * steady["v_truth3_mean"] < .4
        for axis in (1, 2):
            assert .2 < -direction * steady[f"v_truth{axis}_mean"] < .4
            assert -direction * steady[f"friction_applied{axis}_mean"] > .03
        assert steady["relative_error_rms"] < .005
    trace = np.genfromtxt(output / f"{rows[0]['name']}.csv", delimiter=",", names=True)
    running = trace["time"] > .1
    assert np.all(trace["command_kp1"][running] == 0)
    assert np.all(trace["command_kp2"][running] == 0)
    assert np.all(abs(trace["command_kd1"][running] - .81) < .002)
    assert np.all(abs(trace["command_kd2"][running] - .81) < .002)
    assert np.all(abs(trace["command_kp3"][running] - 20) < .13)
    assert np.all(abs(trace["command_kd3"][running] - .6) < .002)
    assert np.max(abs(trace["v_truth1"] - trace["v_reported1"])) > .01
    assert np.max(abs(trace["t_truth3"] - trace["t_reported3"])) > .01
    assert abs(result["positive"]["plant_friction3_mean"] + .23) < 1e-10
    assert abs(result["negative"]["plant_friction3_mean"] - .23) < 1e-10
    for axis in (1, 2):
        assert np.max(abs(trace[f"friction_applied{axis}"])) <= .04 + 1e-12
    manifest = json.loads((output / "MANIFEST.json").read_text())
    assert manifest["build_mode"] == "provided_binary"
    assert manifest["build_command"] is None
    assert not manifest["source_hashes_are_build_provenance"]
    assert manifest["motor3_model"].startswith("Explicit motor_3")

    # One additional short physical case exercises the production synchronization
    # helper and selective application pause; the large exploration stays manual.
    original_case = json.loads((output / f"{rows[0]['name']}.json").read_text())
    synchronized = dict(original_case, c_kp=10., c_velocity_bandwidth=40.,
                        position_feedback_mode="synchronized", feedback_pause_axis=1,
                        feedback_pause_start=1.4, feedback_pause_duration=.008,
                        extra_viscous_1=0., extra_viscous_2=.02067790017359263,
                        extra_viscous_velocity_limit=13.2)
    case_path, trace_path = tmp_path / "synchronized.json", tmp_path / "synchronized.csv"
    case_path.write_text(json.dumps(synchronized))
    run = subprocess.run([str(Path(binary).resolve()), str(model_path), str(case_path), str(trace_path)],
                         capture_output=True, text=True, timeout=30)
    assert run.returncode == 0, run.stderr
    data = np.genfromtxt(trace_path, delimiter=",", names=True)
    active = data["time"] > .01
    assert np.all(data["control_position_time1"][active] == data["control_position_time2"][active])
    assert np.all(data["control_position_time1"][active] <= data["time"][active])
    assert np.all(abs(data["command_kp3"][active] - 10) < .13)
    frames = np.genfromtxt(str(trace_path) + ".events.csv", delimiter=",", names=True,
                          dtype=None, encoding="ascii")
    delayed = frames["application_delivery_tick"] > frames["feedback_delivery_tick"]
    assert int(delayed.sum()) == 4
    assert set(frames["axis"][delayed]) == {1}
    assert np.all(frames["feedback_delivery_tick"] - frames["device_sample_tick"] == 32)
    assert np.max(frames["application_delivery_tick"] - frames["feedback_delivery_tick"]) == 256

    # The selectable one-way mode still drives three real VirtualMotor objects:
    # A has no host spring, while B follows through native D and its host spring.
    one_way = dict(synchronized, coupling_mode="a_leads_b", feedback_pause_axis=0)
    one_way_path, one_way_trace = tmp_path / "one_way.json", tmp_path / "one_way.csv"
    one_way_path.write_text(json.dumps(one_way))
    leading = subprocess.run([str(Path(binary).resolve()), str(model_path),
                              str(one_way_path), str(one_way_trace)],
                             capture_output=True, text=True, timeout=30)
    assert leading.returncode == 0, leading.stderr
    assert "coupling_mode=a_leads_b" in leading.stdout
    data = np.genfromtxt(one_way_trace, delimiter=",", names=True)
    active = data["time"] > .01
    assert np.all(data["bilateral_torque1"] == 0)
    assert np.max(abs(data["bilateral_torque2"])) > .01
    assert np.all(data["command_kp1"][active] == 0)
    assert np.all(abs(data["command_kd1"][active] - .81) < .002)
    assert np.max(abs(data["v_truth1"])) > .2
    assert np.max(abs(data["v_truth2"])) > .2
    assert np.max(abs(data["relative_error"])) < .02
    assert np.all(data["headroom_clipped"] == 0)
    one_way_path.write_text(json.dumps(dict(one_way, coupling_mode="unknown")))
    unknown = subprocess.run([str(Path(binary).resolve()), str(model_path),
                              str(one_way_path), str(one_way_trace)],
                             capture_output=True, text=True, timeout=10)
    assert unknown.returncode != 0
    assert "coupling_mode must be bilateral or a_leads_b" in unknown.stderr

    # A receive phase that initially has no bracket must wait for production
    # synchronization. The historical name must exercise that same path.
    aligned_traces = []
    for mode in ("synchronized", "common_time"):
        delayed_case = dict(original_case, position_feedback_mode=mode, feedback_delay=.0015)
        delayed_path, delayed_trace = tmp_path / (mode + "-delay.json"), tmp_path / (mode + "-delay.csv")
        delayed_path.write_text(json.dumps(delayed_case))
        delayed_run = subprocess.run([str(Path(binary).resolve()), str(model_path),
                                     str(delayed_path), str(delayed_trace)],
                                    capture_output=True, text=True, timeout=30)
        assert delayed_run.returncode == 0, delayed_run.stderr
        data = np.genfromtxt(delayed_trace, delimiter=",", names=True)
        active = data["time"] > .02
        assert np.all(data["control_position_time1"][active] == data["control_position_time2"][active])
        assert np.all(data["control_position_time1"][active] <= data["time"][active])
        aligned_traces.append(delayed_trace.read_bytes())
    assert aligned_traces[0] == aligned_traces[1]

    # A measured starting position inside the clearance changes the initial
    # mechanical state without relabeling the encoder coordinates or link fit.
    edge_case = dict(original_case, shaft_half_gap=.045, shaft_initial_delta=.04)
    edge_path, edge_trace = tmp_path / "gap-edge.json", tmp_path / "gap-edge.csv"
    edge_path.write_text(json.dumps(edge_case))
    edge_run = subprocess.run([str(Path(binary).resolve()), str(model_path),
                              str(edge_path), str(edge_trace)],
                             capture_output=True, text=True, timeout=30)
    assert edge_run.returncode == 0, edge_run.stderr
    edge = np.genfromtxt(edge_trace, delimiter=",", names=True)
    assert edge["coupling_delta"][0] == pytest.approx(.04)
    assert edge["coupling_torque1"][0] == 0
    assert edge["q_truth1"][0] + edge["q_truth3"][0] == 0
    assert np.max(abs(edge["coupling_torque1"])) > .01
    assert event_metrics(Path(str(edge_trace) + ".events.csv"), edge_case)["audit_passed"]

    # Application scheduling delay must age the original wire timestamp, not
    # relabel an old payload as a fresh transport sample. CAN cadence is unchanged.
    app_case = dict(original_case, position_feedback_mode="synchronized",
                    application_feedback_delay=.002)
    app_path, app_trace = tmp_path / "application.json", tmp_path / "application.csv"
    app_path.write_text(json.dumps(app_case))
    app_run = subprocess.run([str(Path(binary).resolve()), str(model_path), str(app_path), str(app_trace)],
                             capture_output=True, text=True, timeout=30)
    assert app_run.returncode == 0, app_run.stderr
    frames = np.genfromtxt(str(app_trace) + ".events.csv", delimiter=",", names=True,
                          dtype=None, encoding="ascii")
    assert np.all(frames["application_delivery_tick"] - frames["feedback_delivery_tick"] == 64)
    assert np.all(frames["feedback_delivery_tick"] - frames["device_sample_tick"] == 32)
    data = np.genfromtxt(app_trace, delimiter=",", names=True)
    active = data["time"] > .02
    assert np.all(data["time"][active] - data["control_position_time1"][active] >= .002 - 1e-12)
    for axis in (1, 2):
        assert np.all(data[f"application_delivery_time{axis}"][active] <= data["time"][active])
        assert np.all(data[f"application_delivery_time{axis}"][active] - data[f"sample_time{axis}"][active] >= .003 - 1e-12)
    events_path = Path(str(app_trace) + ".events.csv")
    assert event_metrics(events_path, app_case)["audit_passed"]
    assert event_metrics(events_path, original_case)["application_delay_violations"] == len(frames)

    # Independent callback measurements can differ per axis. The receive clock
    # and frame cadence must stay unchanged when only application delivery moves.
    asymmetric_case = dict(app_case, application_feedback_delay_a=.00125,
                           application_feedback_delay_b=.00075,
                           application_feedback_delay_c=0.)
    asymmetric_path, asymmetric_trace = tmp_path / "asymmetric.json", tmp_path / "asymmetric.csv"
    asymmetric_path.write_text(json.dumps(asymmetric_case))
    run = subprocess.run([str(Path(binary).resolve()), str(model_path),
                          str(asymmetric_path), str(asymmetric_trace)],
                         capture_output=True, text=True, timeout=30)
    assert run.returncode == 0, run.stderr
    asymmetric_events = Path(str(asymmetric_trace) + ".events.csv")
    assert event_metrics(asymmetric_events, asymmetric_case)["audit_passed"]
    asymmetric_frames = np.genfromtxt(asymmetric_events, delimiter=",", names=True,
                                     dtype=None, encoding="ascii")
    for axis, delay_ticks in ((1, 40), (2, 24), (3, 0)):
        selected = asymmetric_frames[asymmetric_frames["axis"] == axis]
        assert np.all(selected["application_delivery_tick"] - selected["feedback_delivery_tick"] == delay_ticks)
        previous = frames[frames["axis"] == axis]
        np.testing.assert_array_equal(selected["feedback_delivery_tick"], previous["feedback_delivery_tick"])

    # Match the real release: C remains enabled and attached while its wire
    # command changes to zero PD/torque; A/B retain their native damping.
    for plateau in (.6, 2.):
        release_time = .3 + .25 + plateau
        release_case = dict(original_case, scenario="c_neutral_release", release_plateau=plateau,
                            duration=release_time+5.05, trace_rate=500)
        release_path = tmp_path / f"c-neutral-{plateau}.json"
        release_trace = tmp_path / f"c-neutral-{plateau}.csv"
        release_path.write_text(json.dumps(release_case))
        released = subprocess.run([str(Path(binary).resolve()), str(model_path),
                                   str(release_path), str(release_trace)],
                                  capture_output=True, text=True, timeout=30)
        assert released.returncode == 0, released.stderr
        data = np.genfromtxt(release_trace, delimiter=",", names=True)
        frames = np.genfromtxt(str(release_trace)+".events.csv", delimiter=",", names=True,
                              dtype=None, encoding="ascii")
        c_frames = frames[frames["axis"] == 3]
        zero = c_frames["command_hex"] == "7fff7ff0000007ff"
        first = np.flatnonzero(zero)[0]
        assert np.all(zero[first:])
        actual_release = c_frames["device_sample_tick"][first] / 32000.
        assert release_time <= c_frames["send_tick"][first] / 32000. < release_time+.002
        assert data["time"][-1] - actual_release >= 5.
        after = data["time"] >= actual_release
        assert np.all(data["coupling_active"] == 1)
        for axis in (1, 2, 3):
            assert np.all(data[f"status{axis}"][after] == 1)
        assert np.all(data["command_kp3"][after] == 0)
        assert np.all(data["command_kd3"][after] == 0)
        assert np.all(data["command_kd1"][after] > .8)
        assert np.all(data["command_kd2"][after] > .8)
        assert abs(data["v_truth3"][after][0]) > .1
        assert data["q_truth3"][after][1] > data["q_truth3"][after][0]
        assert np.max(abs(data["coupling_torque1"][after])) > .001
        assert event_metrics(Path(str(release_trace)+".events.csv"), release_case)["audit_passed"]

    for bad in (dict(release_plateau=.2), dict(duration=3.2), dict(release_time=1.)):
        release_path.write_text(json.dumps(dict(release_case, **bad)))
        rejected = subprocess.run([str(Path(binary).resolve()), str(model_path),
                                   str(release_path), str(release_trace)],
                                  capture_output=True, text=True, timeout=10)
        assert rejected.returncode != 0
        assert "release" in rejected.stderr.lower()

    # A too-wide decoded bracket requires neutral output, never a latest fallback.
    synchronized["synchronization_max_bracket_gap"] = .0005
    case_path.write_text(json.dumps(synchronized))
    invalid = subprocess.run([str(Path(binary).resolve()), str(model_path), str(case_path), str(trace_path)],
                             capture_output=True, text=True, timeout=30)
    assert invalid.returncode != 0
    assert "neutral output required" in invalid.stderr

    # File references are strict500Hz native commands, never arbitrary pose jumps.
    invalid_rows = {
        "clock": "time,q,v\n0,0,0\n0.003,0,0\n",
        "finite": "time,q,v\n0,nan,0\n",
        "native": "time,q,v\n0,12.4,0\n",
    }
    for label, rows in invalid_rows.items():
        ref = tmp_path / (label + ".csv")
        ref.write_text(rows)
        case_path.write_text(json.dumps(dict(original_case, reference_file=str(ref))))
        rejected = subprocess.run([str(Path(binary).resolve()), str(model_path), str(case_path), str(trace_path)],
                                  capture_output=True, text=True, timeout=10)
        assert rejected.returncode != 0, label
        assert "reference" in rejected.stderr.lower(), rejected.stderr


def test_control_modes_use_native_wire_gain_limits_and_causal_feedback(tmp_path):
    binary = os.environ.get('DM_THREE_MOTOR_FIXTURE')
    if not binary:
        pytest.skip('DM_THREE_MOTOR_FIXTURE must identify the offline fixture')
    models, registry, namespace = load_profile(REPO/'config/bilateral_optimized_simulation_20261104.yaml')
    model = tmp_path/'models.json'; model.write_text(json.dumps(models))
    case = dict(calibration_file=str(registry), calibration_namespace=namespace,
                position_feedback_mode='latest', stiffness=200., coupling_damping=.5,
                local_damping=.005, friction_fraction=0., trace_rate=500)
    for mode,k,expected_kp in [('differential_torque',200.,0.),('shared_reference',200.,400.),('native',500.,500.)]:
        parameters=dict(case,control_mode=mode,stiffness=k)
        path=tmp_path/(mode+'.json');trace=tmp_path/(mode+'.csv')
        path.write_text(json.dumps(parameters))
        run=subprocess.run([binary,str(model),str(path),str(trace)],capture_output=True,text=True,timeout=30)
        assert run.returncode==0,run.stderr
        data=np.genfromtxt(trace,delimiter=',',names=True)
        active=data['time']>.1
        for axis in (1,2):
            np.testing.assert_allclose(data[f'command_kp{axis}'][active],expected_kp,atol=500/4095.)
            assert np.isfinite(data[f'estimated_torque{axis}']).all()
        assert event_metrics(Path(str(trace)+'.events.csv'),parameters)['audit_passed']
    for parameters in [dict(case,control_mode='shared_reference',stiffness=500.),
                       dict(case,control_mode='native',position_feedback_mode='synchronized'),
                       dict(case,control_mode='unknown')]:
        path.write_text(json.dumps(parameters))
        run=subprocess.run([binary,str(model),str(path),str(trace)],capture_output=True,text=True,timeout=30)
        assert run.returncode!=0
