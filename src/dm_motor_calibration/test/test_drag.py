import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
from urllib.request import urlopen

import pytest
from rclpy.qos import QoSProfile, ReliabilityPolicy

from dm_motor_calibration.data import CalibrationError, atomic_json, read_json
from dm_motor_calibration.dashboard_data import DISPLAY_FIELDS, normalize_drag_settings, normalize_settings
from dm_motor_calibration.conditioning import StageLimits
from dm_motor_calibration.experiment import guard
from dm_motor_calibration.ros_node import CalibrationNode, require_drag_capability, motor_identity
from dm_motor_calibration.ros_node import require_fault_reset
from dm_motor_control.topic_client import motor_topics
from dm_motor_interfaces.msg import ExternalTorque, MotorConfiguration, MotorRequest, MotorSetpoint, MotorState, MotorTarget
from dm_motor_interfaces.srv import CalibrationControl
from test_dashboard_integration import start_dashboard
from test_ros_calibration import scene
from test_workflow import calibration
from test_system_parameters import candidate_report


@pytest.mark.parametrize("values", [
    None, {}, {"calibration_file": "", "compensation_fraction": 0.8},
    {"calibration_file": "model", "duration": 7, "compensation_fraction": 0.8},
    {"calibration_file": "model", "duration": 601, "compensation_fraction": 0.8},
    {"calibration_file": "model", "duration": True, "compensation_fraction": 0.8},
    {"calibration_file": "model", "duration": 8, "compensation_fraction": 0.8},
    {"calibration_file": "model", "compensation_fraction": 1.1},
    {"calibration_file": "model", "compensation_fraction": float("nan")},
    {"calibration_file": "model", "compensation_fraction": 0.8, "kp": 0.1},
])
def test_drag_request_is_narrow_finite_and_requires_a_model(values):
    with pytest.raises(CalibrationError):
        normalize_drag_settings(values)


@pytest.mark.parametrize("name,value", [
    ("max_speed", 0), ("max_speed", True), ("max_speed", "3"), ("max_speed", float("inf")),
    ("max_travel", -1), ("max_travel", float("nan")), ("max_travel", None),
    ("max_speed", 3.0), ("max_travel", 6.0),
    ("drag_speed_ceiling", 100), ("feedback_timeout", 1), ("max_temperature", 100),
])
def test_drag_start_rejects_constraint_overrides_bypassing_configuration(name, value):
    with pytest.raises(CalibrationError):
        normalize_drag_settings({"calibration_file": "model", "compensation_fraction": 0.5,
                                 name: value})
    with pytest.raises(CalibrationError):
        normalize_settings({"host_protection_enabled": False})


def test_all_acquisitions_accept_finite_motion_without_application_thermal_trips():
    settings = StageLimits(0.4, 1.0, 0.7, 48, 0.08)
    for observation in ((0.037, 1.233211233211236, .03663, 24),
                        (2.72946, 5.921855921855922, .1734, 24),
                        (150., 40., 9.5, 80)):
        guard(*observation)
    for observation in ((float("nan"), 0, 0, 24), (0, float("inf"), 0, 24)):
        with pytest.raises(CalibrationError, match="Nonfinite"):
            guard(*observation)


def test_drag_requires_identity_and_encoding_not_extra_motion_protection():
    state = MotorState(position=-125., mode=MotorTarget.MIT, ready=True,
        absolute_position_valid=True, pmax=12.5, vmax=50., tmax=10.,
        host_protection_enabled=False)
    capabilities = MotorConfiguration(host_protection_enabled=False, measured_velocity_limit=0.,
                                      estimated_torque_limit=0., measured_torque_limit=0.)
    require_drag_capability(state, capabilities)
    for field, value in (("mode", 2), ("ready", False), ("absolute_position_valid", False),
                         ("pmax", float("nan")), ("vmax", 0.), ("tmax", -1.)):
        previous = getattr(state, field)
        setattr(state, field, value)
        with pytest.raises(CalibrationError, match="ready MIT"):
            require_drag_capability(state, capabilities)
        setattr(state, field, previous)


def test_constraint_observation_reports_only_received_driver_values():
    node = SimpleNamespace(state=None, driver_configuration=None)
    assert CalibrationNode.driver_constraint_observation(node) == {
        "state_limits": None, "last_preflight_configuration": None}
    node.state = MotorState(torque_limit=0.8, velocity_limit=13.0, kp_limit=500.0, kd_limit=1.0,
                            position_min=-350.0, position_max=350.0, tmax=10.0, host_protection_enabled=True)
    observation = CalibrationNode.driver_constraint_observation(node)
    assert observation["state_limits"]["torque_limit"] == 0.8
    assert observation["state_limits"]["tmax"] == 10.0
    assert observation["last_preflight_configuration"] is None
    node.driver_configuration = MotorConfiguration(measured_torque_limit=1.0, measured_velocity_limit=13.0,
                                                   watchdog_timeout=0.2)
    observation = CalibrationNode.driver_constraint_observation(node)
    assert observation["last_preflight_configuration"]["watchdog_timeout"] == 0.2
    assert observation["last_preflight_configuration"]["measured_torque_limit"] == 1.0
    assert set(observation["last_preflight_configuration"]) == set(node.driver_configuration.get_fields_and_field_types())


def test_fourier_reference_speed_edit_range_uses_driver_not_old_startup_value():
    node = SimpleNamespace(constraint_ceilings={"fourier_reference_speed": 6.6,
        "fourier_minimum_peak_speed": 6.346, "precision_max_speed": 7.2, "max_temperature": 48.0},
        state=MotorState(velocity_limit=13.0, vmax=50.0))
    bounds = CalibrationNode.constraint_bounds(node)
    assert bounds["fourier_reference_speed"]["max"] == 13.0
    assert bounds["fourier_minimum_peak_speed"]["max"] == 13.0
    assert bounds["precision_max_speed"]["max"] == 13.0
    assert bounds["max_temperature"]["max"] == 48.0


def test_fault_reset_requires_disabled_stationary_host_fault():
    state = MotorState(simulated=True, ready=True, absolute_position_valid=True, feedback_fresh=True,
                       phase=MotorState.FAULT, status=0, host_fault=True)
    limits = StageLimits(0.4, 1, 0.7, 48, 0.08)
    require_fault_reset(state, False, limits)
    for field, value in (("simulated", False), ("phase", MotorState.ENABLED), ("status", 1),
                         ("host_fault", False), ("device_fault", True), ("velocity", 0.06),
                         ("feedback_fresh", False), ("target_active", True), ("task_active", True),
                         ("torque", float("nan"))):
        original = getattr(state, field)
        setattr(state, field, value)
        with pytest.raises(CalibrationError):
            require_fault_reset(state, False, limits)
        setattr(state, field, original)


def saved_model(scene, *, status="completed", identity=None):
    root = Path(scene.options["output_directory"]) / "20260101T000000-00000001"
    root.mkdir(parents=True, exist_ok=True)
    identity = identity or motor_identity(scene.state, scene.motor)
    calibration().save(root / "calibration.json", identity)
    atomic_json(root / "report.json", {"status": status, "stop_confirmed": True,
                                     "experiment": "calibrate", "identity": identity})
    return root / "calibration.json"


@pytest.mark.parametrize("scene", [{
    "calibration": {"max_torque": 0.4},
    "driver": {"host_protection_enabled": True, "position_min": -100.0, "position_max": 100.0,
               "position_limit": 0.0, "torque_limit": 0.8, "velocity_limit": 13.0, "measured_velocity_limit": 13.0},
}], indirect=True)
def test_constraint_edits_are_atomic_bounded_and_reach_next_drag_not_old_report(scene):
    web = start_dashboard(scene)
    original = web.current["state"]["calibration_configuration"]
    code, schema = web.request("/api/stage-parameters")
    assert code == 200 and schema["fields"]["max_torque"]["max"] == scene.state.tmax
    assert "constraints" in schema["groups"]
    for changes in ({"max_torque": scene.state.tmax + 0.1}, {"max_temperature": original["max_temperature"] + 1},
                    {"max_torque": 0.6, "max_travel": 0.01}, {"target_validity": 0.001},
                    {"max_torque": 0.0}, {"precision_static_confirmations": 0}):
        assert web.request("/api/configure", web.body(changes))[0] == 409, changes
        web.update()
        assert web.current["state"]["calibration_configuration"] == original
        assert scene.state.phase == MotorState.DISABLED
    changes = {"max_torque": 0.6, "precision_max_torque": 0.5, "fourier_max_torque": 0.6,
               "compensation_slew": 2.0, "compensation_filter": 0.005, "target_validity": 0.045}
    code, response = web.request("/api/configure", web.body(changes))
    assert code == 200, response
    web.wait(lambda data: data["state"]["generation"] >= response["generation"])
    state = web.current["state"]
    assert all(state["calibration_configuration"][name] == value for name, value in changes.items())
    assert state["precision_settings"]["max_torque"] == 0.5
    assert state["fourier_settings"]["max_torque"] == 0.6
    model = saved_model(scene)
    targets = []
    subscription = scene.node.create_subscription(
        MotorSetpoint, scene.motor + "/setpoint", targets.append,
        QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
    values = {"calibration_file": str(model), "compensation_fraction": 0.5}
    assert web.request("/api/drag/start", web.body(values, start=True))[0] == 200
    web.wait(lambda data: data["state"]["phase"] == "running")
    assert web.current["state"]["active_limits"]["max_torque"] == 0.6
    assert web.current["state"]["configuration"]["compensation_slew"] == 2.0
    assert web.request("/api/configure", web.body({"max_torque": 0.5}))[0] == 409
    web.wait(lambda data: data["state"]["samples"] > 30)
    assert targets and targets[-1].valid_for == 0.045
    assert web.request("/api/stop", {})[0] == 200
    web.wait(lambda data: data["state"]["phase"] == "completed" and data["state"]["stop_confirmed"])
    output = Path(web.current["state"]["output_directory"])
    assert read_json(output / "report.json")["configuration"]["max_torque"] == 0.6
    code, response = web.request("/api/configure", web.body({"max_torque": 0.5, "target_validity": 0.04}))
    assert code == 200, response
    web.wait(lambda data: data["state"]["generation"] >= response["generation"])
    assert web.current["state"]["configuration"]["max_torque"] == 0.6
    assert web.current["state"]["calibration_configuration"]["max_torque"] == 0.5
    assert read_json(output / "report.json")["configuration"]["max_torque"] == 0.6
    assert web.request("/api/drag/start", web.body(values, start=True))[0] == 200
    web.wait(lambda data: data["state"]["phase"] == "running")
    assert web.current["state"]["active_limits"]["max_torque"] == 0.5
    assert web.current["state"]["configuration"]["target_validity"] == 0.04
    scene.wait(lambda: targets[-1].valid_for == 0.04)
    assert web.request("/api/stop", {})[0] == 200
    web.wait(lambda data: data["state"]["phase"] == "completed" and data["state"]["stop_confirmed"])
    scene.node.destroy_subscription(subscription)


def test_manual_drag_display_is_bounded_and_rotates_without_large_status_messages():
    node = SimpleNamespace(drag_settings={}, display_rows=[], display_json=[], display_sent=0, display_epoch=0)
    for index in range(40001):
        row = dict.fromkeys(DISPLAY_FIELDS, 0.0)
        row["time"] = index * 0.2
        CalibrationNode.append_display(node, row)
        assert len(node.display_rows) <= 20000
    assert node.display_epoch == 3 and len(node.display_rows) == 10001
    assert node.display_sent == 10000
    assert node.display_rows[0][1] == 6000.0
    assert node.display_rows[-1][1] == 8000.0
    assert [row[0] for row in node.display_rows] == list(range(10001))
    assert json.loads(node.display_json[-1]) == node.display_rows[-1]


def test_manual_drag_recording_failure_ends_acquisition():
    node = SimpleNamespace(run_open=True, stopping=False, drag_recorder=SimpleNamespace(error=OSError("disk full")),
                           fail=Mock())
    CalibrationNode.tick(node)
    node.fail.assert_called_once_with("Manual drag recording failed: disk full")


@pytest.mark.parametrize("scene", [{"driver": {
    "host_protection_enabled": True, "position_min": -10.0, "position_max": 10.0,
    "position_limit": 0.0, "velocity_limit": 8.0, "measured_velocity_limit": 8.0,
}}], indirect=True)
def test_independent_drag_runs_past_calibration_duration_until_user_stop(scene):
    web = start_dashboard(scene)
    code, configured = web.request("/api/configure", web.body({"duration": 8.0}))
    assert code == 200, configured
    web.wait(lambda data: data["state"]["generation"] >= configured["generation"])
    model = saved_model(scene)
    original = web.current["state"]["calibration_configuration"]
    models = web.request("/api/runs")[1]["runs"]
    assert models[0]["eligible"] and models[0]["domain"] == calibration().domain
    targets = []
    subscription = scene.node.create_subscription(
        MotorSetpoint, scene.motor + "/setpoint", targets.append,
        QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
    try:
        body = web.body({"calibration_file": str(model), "compensation_fraction": 0.5}, start=True)
        code, result = web.request("/api/drag/start", body)
        assert code == 200, result
        web.wait(lambda data: data["state"]["phase"] == "running")
        state = web.current["state"]
        assert state["experiment"] == "compensate" and state["trajectory_control"] == "friction_only"
        assert state["configuration"]["duration"] is None
        assert state["configuration"]["drag_stop_policy"] == "operator"
        assert state["progress"] is None
        assert web.current["capabilities"]["drag_manual_stop"]
        assert state["configuration"]["compensation_fraction"] == 0.5
        assert state["calibration_configuration"] == original
        assert web.request("/api/start", web.body({}, start=True))[0] == 409
        assert web.request("/api/configure", web.body({"duration": 40.0}))[0] == 409
        assert web.request("/api/drag/start", web.body(body["settings"], start=True))[0] == 409
        web.wait(lambda data: data["state"]["leg_elapsed"] > original["duration"] + 1, timeout=14)
        assert web.current["state"]["phase"] == "running", web.current["state"]["error"]
        output = Path(web.current["state"]["output_directory"])
        assert (output / "samples.pending.csv").stat().st_size > 0
        assert web.request("/api/stop", {})[0] == 200
        web.wait(lambda data: data["state"]["phase"] in ("completed", "failed") and data["state"]["stop_confirmed"])
        assert web.current["state"]["phase"] == "completed", web.current["state"]["error"]
        assert targets and all(message.target.kp == message.target.kd == 0 for message in targets)
        assert all(abs(message.target.torque) < 1e-9 for message in targets), "No bias or unsolicited torque at rest"
        assert web.current["state"]["calibration_configuration"] == original
        assert scene.state.phase == MotorState.DISABLED
        output = Path(web.current["state"]["output_directory"])
        report = read_json(output / "report.json")
        assert report["configuration"]["duration"] is None and report["stop_confirmed"]
        assert not report["error"]
        assert not (output / "samples.pending.csv").exists()
        with (output / "samples.csv").open() as stream:
            assert sum(1 for _ in stream) - 1 == report["samples"]
        code, details = web.request("/api/run?run=" + output.name)
        assert code == 200 and details["raw_samples"] == report["samples"]
        assert report["source_fit"]["parameters"]["bias"] == 0.2
        assert not (output / "calibration.json").exists(), "Drag must not publish a new calibration"
        web.update()
        save_body = {"run": model.parent.name, "test_run": output.name, "confirm": True,
                     "controller_id": web.current["state"]["controller_id"], "generation": web.current["state"]["generation"]}
        assert web.request("/api/parameters/save", save_body)[0] == 409, "Idle-only drag is not an assisted-motion test"
        code, result = web.request("/api/configure", web.body({"model": "viscous"}))
        assert code == 200, result
        web.wait(lambda data: data["state"]["generation"] >= result["generation"])
        assert web.current["state"]["calibration_configuration"]["model"] == "viscous"
        assert web.current["state"]["experiment"] == "compensate", "Keep last drag result associated with its run"
        assert web.request("/api/start", web.body({"experiment": "calibrate"}, start=True))[0] == 200
        web.wait(lambda data: data["state"]["phase"] == "running")
        assert web.current["state"]["experiment"] == "calibrate"
        assert web.current["state"]["configuration"]["duration"] == original["duration"]
        assert web.current["state"]["configuration"]["compensation_fraction"] == original["compensation_fraction"]
        assert web.current["state"]["drag_settings"] is None
        assert web.request("/api/stop", {})[0] == 200
        web.wait(lambda data: data["state"]["phase"] == "failed" and data["state"]["stop_confirmed"])
    finally:
        scene.node.destroy_subscription(subscription)


def test_drag_rejects_failed_wrong_identity_and_malformed_requests_without_motion(scene):
    web = start_dashboard(scene)
    original = web.current["state"]["calibration_configuration"]
    model = saved_model(scene, status="failed")
    values = {"calibration_file": str(model), "compensation_fraction": 0.8}
    assert web.request("/api/drag/start", web.body(values, start=True))[0] == 409
    saved_model(scene, identity={**motor_identity(scene.state, scene.motor), "motor_id": 99})
    assert web.request("/api/drag/start", web.body(values, start=True))[0] in (400, 409)
    client = scene.node.create_client(CalibrationControl, scene.prefix + "/calibration/dashboard_control")
    scene.wait(client.service_is_ready)
    for settings in ({"drag_settings": None},
                     {"drag_settings": {**values, "calibration_file": str(model.parent / "missing.json")}}):
        request = CalibrationControl.Request(
            operation=CalibrationControl.Request.START, valid_for=1.0,
            controller_id=web.current["state"]["controller_id"], generation=web.current["state"]["generation"],
            settings_json=json.dumps(settings))
        request.header.stamp = scene.node.get_clock().now().to_msg()
        future = client.call_async(request)
        scene.wait(future.done)
        assert not future.result().success
        web.update()
        assert web.current["state"]["phase"] == "idle"
        assert web.current["state"]["experiment"] == original["experiment"]
        assert web.current["state"]["calibration_configuration"] == original
        assert scene.state.phase == MotorState.DISABLED


def test_manual_drag_does_not_require_obsolete_driver_motion_protection(scene):
    web = start_dashboard(scene)
    model = saved_model(scene)
    original = web.current["state"]["calibration_configuration"]
    code, response = web.request("/api/drag/start", web.body({
        "calibration_file": str(model), "compensation_fraction": 0.5}, start=True))
    assert code == 200, response
    web.wait(lambda data: data["state"]["phase"] == "running")
    assert scene.state.status == 1
    assert web.current["state"]["calibration_configuration"] == original
    assert web.request("/api/stop", {})[0] == 200
    web.wait(lambda data: data["state"]["phase"] == "completed" and data["state"]["stop_confirmed"])


@pytest.mark.parametrize("candidate", [False, True], ids=["qualified-model", "user-reviewed-candidate"])
@pytest.mark.parametrize("scene", [{
    "calibration": {"max_speed": 1.0, "max_travel": 0.7, "max_torque": 0.4,
                    "amplitude": 0.4, "frequency": 0.06},
    "driver": {"host_protection_enabled": True, "position_min": -100.0, "position_max": 100.0,
               "position_limit": 0.0, "velocity_limit": 13.0, "measured_velocity_limit": 13.0},
}], indirect=True)
def test_simulated_manual_drag_crosses_old_limits_without_overriding_driver_or_calibration(scene, candidate):
    web = start_dashboard(scene)
    model = saved_model(scene)
    if candidate:
        model.unlink()
        model = model.parent / "report.json"
        atomic_json(model, candidate_report(motor_identity(scene.state, scene.motor)))
    original = web.current["state"]["calibration_configuration"]
    entry = next(item for item in web.request("/api/runs")[1]["runs"] if item["id"] == model.parent.name)
    assert entry["eligible"] and entry["automatic_qualified"] is not candidate
    assert web.current["capabilities"]["drag_manual_motion"]
    values = {"calibration_file": str(model), "compensation_fraction": 0.5}
    code, response = web.request("/api/drag/start", web.body({**values, "max_speed": 6.0}, start=True))
    assert code == 400, response
    assert scene.state.phase == MotorState.DISABLED
    code, response = web.request("/api/drag/start", web.body(values, start=True))
    assert code == 200, response
    web.wait(lambda data: data["state"]["phase"] == "running")
    assert web.current["state"]["active_limits"]["max_speed"] is None
    assert web.current["state"]["active_limits"]["max_travel"] is None
    assert web.current["state"]["calibration_configuration"] == original
    origin = scene.state.position
    force = scene.node.create_publisher(ExternalTorque, scene.motor + "/simulation/external_torque", 1)
    sequence = 0
    def hand():
        nonlocal sequence
        assert scene.state.simulated, "External force is exclusively a virtual-plant test"
        sequence += 1
        message = ExternalTorque(source="drag_limit_test", sequence=sequence, valid_for=0.2,
                                 torque=0.657 + 0.2 * (16.0 - scene.state.velocity))
        message.header.stamp = scene.node.get_clock().now().to_msg()
        force.publish(message)
    try:
        scene.wait(lambda: force.get_subscription_count() > 0)
        scene.wait(lambda: scene.state.velocity > 14.0 and scene.state.position - origin > 13.0,
                   timeout=4, action=hand)
        web.update()
        assert web.current["state"]["phase"] == "running", web.current["state"]["error"]
        assert web.current["state"]["configuration"]["max_speed"] is None
        assert web.current["state"]["calibration_configuration"]["max_speed"] == 1
        assert scene.state.velocity_limit == scene.state.vmax and not scene.state.host_fault
        sequence += 1
        clear = ExternalTorque(source="drag_limit_test", sequence=sequence, valid_for=0.1, torque=0.0)
        clear.header.stamp = scene.node.get_clock().now().to_msg()
        force.publish(clear)
        assert web.request("/api/stop", {})[0] == 200
        web.wait(lambda data: data["state"]["stop_confirmed"] and data["state"]["phase"] == "completed")
        report = read_json(Path(web.current["state"]["output_directory"]) / "report.json")
        assert report["configuration"]["max_speed"] is None and report["configuration"]["max_travel"] is None
        assert report["configuration"]["drag_motion_policy"] == "thermal_only"
        assert report["configuration"]["driver_motion_limits"]["speed_stop"] is None
        assert report["configuration"]["driver_motion_limits"]["motor_enable_policy"] == "explicit_stop_or_driver_temperature"
        assert report["configuration"]["drag_speed_policy"] == "operator"
        assert web.current["state"]["calibration_configuration"] == original
        registry = Path(scene.config["system_parameters_file"])
        before_save = registry.read_bytes()
        run_entry = next(item for item in web.request("/api/runs")[1]["runs"] if item["id"] == model.parent.name)
        assert run_entry["save_test_run"] == web.current["state"]["run_id"]
        web.wait(lambda data: abs(data["state"]["motor"]["velocity"]) <= 0.05, timeout=8)
        save_body = {"run": model.parent.name, "test_run": run_entry["save_test_run"], "confirm": False,
                     "controller_id": web.current["state"]["controller_id"], "generation": web.current["state"]["generation"]}
        assert web.request("/api/parameters/save", save_body)[0] == 400
        assert registry.read_bytes() == before_save
        code, result = web.request("/api/parameters/save", {**save_body, "confirm": True})
        assert code == 200, result
        assert result["saved"]["drag_run"] == run_entry["save_test_run"]
        assert registry.read_bytes() != before_save
        if candidate:
            from dm_motor_control.system_parameters import SystemParameters
            from dm_motor_calibration.system_parameters import load_calibration
            store = SystemParameters(registry)
            entry = store.calibration(scene.motor, True, "mechanical")
            assert entry["qualified"] is False and entry["approval"]["user_accepted"] is True
            assert load_calibration(store, motor_identity(scene.state, scene.motor)).parameters["coulomb"] == 0.08
            assert "diagnostics" not in entry["fit"]
            assert read_json(model)["fourier"]["metrics"]["validation_rmse"] == 0.04
        assert scene.state.status == 0
        assert web.request("/api/parameters/save", {**save_body, "confirm": True})[0] == 409
        run = web.current["state"]["run_id"]
        web.wait(lambda _data: web.request("/api/report-status?run=" + run)[1]["status"] == "ready", timeout=15)
        with urlopen(web.url + "/api/report?run=" + run, timeout=5) as response:
            html = response.read().decode()
            assert "手动拖动，不设额外速度 / 相对行程门限" in html
            assert "拖动由用户开启和停止，无定时结束" in html
    finally:
        scene.node.destroy_publisher(force)


def test_ordinary_torque_stream_accepts_fast_motion_and_neutral_stays_enabled(scene):
    """The former manual-drag exception is now the ordinary driver contract."""
    topics = motor_topics(scene.node, scene.motor)
    endpoint = topics.endpoint("operation")
    scene.wait(endpoint.is_ready)
    scene.call(endpoint, MotorRequest(operation=MotorRequest.ENABLE))
    scene.wait(lambda: scene.state.phase == MotorState.ENABLED)
    force = scene.node.create_publisher(ExternalTorque, scene.motor + "/simulation/external_torque", 1)
    sequence = 0
    def drive():
        nonlocal sequence
        assert scene.state.simulated
        sequence += 1
        force_message = ExternalTorque(source="ordinary_motion_test", sequence=sequence, valid_for=.2,
                                       torque=.657 + .2 * (16. - scene.state.velocity))
        force_message.header.stamp = scene.node.get_clock().now().to_msg()
        force.publish(force_message)
        target = MotorSetpoint(sequence=sequence, valid_for=.1, target=MotorTarget(mode=MotorTarget.MIT))
        target.header.stamp = scene.node.get_clock().now().to_msg()
        topics.publish_target(target)
    try:
        scene.wait(lambda: force.get_subscription_count() > 0)
        scene.wait(lambda: scene.state.velocity > 14., timeout=4, action=drive)
        assert scene.state.phase == MotorState.ENABLED and not scene.state.host_fault
        scene.call(endpoint, MotorRequest(operation=MotorRequest.NEUTRAL))
        scene.wait(lambda: scene.state.output_inhibited and not scene.state.target_active)
        assert scene.state.phase == MotorState.ENABLED and scene.state.status == 1
        scene.call(endpoint, MotorRequest(operation=MotorRequest.DISABLE))
        scene.wait(lambda: scene.state.phase == MotorState.DISABLED and scene.state.status == 0)
    finally:
        scene.node.destroy_publisher(force)
