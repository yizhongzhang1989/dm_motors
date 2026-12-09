"""Isolated opt-in disabled native80 observation; no live deployment.

Private request kind12 uses existing MotorRequest wire fields, with ARM1/CANCEL2,
addresses=[80], valid_for<=.05 and duration .05..2.1s/0. Default parameter is false.
No interface, broker, transport, command, neutral or STOP implementation change.
"""
from pathlib import Path
import shutil


def transform(root):
    root = Path(root)
    changes = []
    def replace(name, old, new):
        path = root / name
        text = path.read_text()
        if text.count(old) != 1:
            raise ValueError(f'Unexpected source {name}: {old[:70]} count={text.count(old)}')
        path.write_text(text.replace(old, new))
        changes.append(dict(file=name, before=old, after=new))

    replace('include/dm_motor_control/runtime.hpp',
        '  uint8_t register_address{80};\n};\nstruct PositionObservation',
        '''  uint8_t register_address{80};
  bool disabled_read_only{false};
  uint64_t disabled_until_steady{0};
};
struct PositionObservation''')
    replace('src/runtime.cpp', '''    if (m.state.phase != Phase::Enabled || m.state.feedback.status != 1 ||
      !fresh(pending.motor, now) || !m.state.absolute_position_valid ||
      m.state.mode != Mode::Mit || m.target.mode != Mode::Mit ||
      now < m.last_command || now - m.last_command > configs[pending.motor].command_timeout)
    {return false;}''', '''    if (pending.result.context.disabled_read_only) {
      if (m.state.phase != Phase::Disabled || m.state.feedback.status != 0 ||
        m.stop_requested || !fresh(pending.motor, now) || !m.state.absolute_position_valid ||
        m.state.mode != Mode::Mit ||
        now >= pending.result.context.disabled_until_steady * 1e-9) {return false;}
    } else {
      if (m.state.phase != Phase::Enabled || m.state.feedback.status != 1 ||
        !fresh(pending.motor, now) || !m.state.absolute_position_valid ||
        m.state.mode != Mode::Mit || m.target.mode != Mode::Mit ||
        now < m.last_command || now - m.last_command > configs[pending.motor].command_timeout)
      {return false;}
    }''')
    replace('src/runtime.cpp', '''  Impl::PositionPending pending;
  pending.motor = b.index(name);''', '''  if (context.disabled_read_only) {
    const double remaining = context.disabled_until_steady * 1e-9 - now;
    if (context.register_address != 80 || remaining <= .02 || remaining > 2.1) {return false;}
  } else if (context.disabled_until_steady) {
    throw std::invalid_argument("active observation cannot carry a disabled deadline");
  }
  Impl::PositionPending pending;
  pending.motor = b.index(name);''')
    replace('include/dm_motor_control/position_observation_schedule.hpp',
        '  uint8_t register_address{80};\n  bool operator==',
        '  uint8_t register_address{80};\n  bool disabled_read_only{false};\n  bool operator==')
    replace('include/dm_motor_control/position_observation_schedule.hpp',
        '           register_address == other.register_address;',
        '           register_address == other.register_address && disabled_read_only == other.disabled_read_only;')
    replace('src/motor_node.cpp', '#include "dm_motor_control/position_observation_schedule.hpp"',
        '#include "dm_motor_control/position_observation_schedule.hpp"\n#include "dm_motor_control/disabled_position_observation.hpp"')
    replace('src/motor_node.cpp', '  PositionObservationSchedule observation_schedule;',
        '''  PositionObservationSchedule observation_schedule;
  DisabledPositionObservationSession disabled_observation;
  rclcpp::Publisher<api::msg::MotorPositionObservation>::SharedPtr disabled_observation_publisher;''')
    replace('src/motor_node.cpp', '  double native_position_observation_rate_{0};',
        '  bool allow_disabled_position_observation_{false};\n  double native_position_observation_rate_{0};')
    replace('src/motor_node.cpp', '''      declare_parameter<std::string>("position_observation_sensor", "motor", startup_only));''',
        '''      declare_parameter<std::string>("position_observation_sensor", "motor", startup_only));
    allow_disabled_position_observation_ = declare_parameter<bool>(
      "allow_disabled_position_observation", false, startup_only);
    if (allow_disabled_position_observation_ &&
      (native_position_observation_rate_ != 125 || position_observation_register_ != 80)) {
      throw std::invalid_argument("disabled observation requires native125Hz motor80 observer");
    }''')
    replace('src/motor_node.cpp', '''  void reset_targets(Axis & axis)
  {
    axis.sequence = 0;''', '''  void reset_targets(Axis & axis)
  {
    if (axis.disabled_observation.configured()) {
      axis.bus->retire_position_observation(axis.config.name, "disabled observation source ended");
      axis.disabled_observation.clear();
    }
    axis.sequence = 0;''')
    replace('src/motor_node.cpp', '''          axis.endpoint + "position_observation", qos);''',
        '''          axis.endpoint + "position_observation", qos);
        if (allow_disabled_position_observation_) {
          axis.disabled_observation_publisher = create_publisher<api::msg::MotorPositionObservation>(
            axis.endpoint + "disabled_position_observation", qos);
        }''')
    replace('src/motor_node.cpp', '''            queue_publication(ObservationPublication{axis.position_observation_publisher, std::move(msg)});''',
        '''            auto publisher = sample.context.disabled_read_only ?
              axis.disabled_observation_publisher : axis.position_observation_publisher;
            if (!publisher) {throw std::logic_error("disabled observation publisher not configured");}
            queue_publication(ObservationPublication{publisher, std::move(msg)});''')
    replace('src/motor_node.cpp', '''    axis.handlers[Request::OPERATION_RESULT] =''',
        '''    // Private experimental kind12: explicit read-only interval, no keepalive renewal.
    axis.handlers[12] = [this, &axis](const Request::SharedPtr req, Reply::SharedPtr response) {
      std::lock_guard<std::mutex> guard(mutex_);
      try {
        if (!allow_disabled_position_observation_ || req->valid_for > .05 ||
          req->write || req->addresses != std::vector<uint8_t>{80} || !req->raw_values.empty() ||
          !req->token.empty() || !req->owner.empty() || req->mode || req->data || req->value != 0 ||
          req->task_id || req->operation_id) {
          throw std::invalid_argument("disabled observation requires opt-in and exact read-only80 fields");
        }
        const double time = steady_seconds();
        if (req->operation == 2 && req->duration == 0) {
          if (!axis.disabled_observation.configured() ||
            axis.disabled_observation.source() != req->client_id) {
            throw std::runtime_error("no matching disabled observation to cancel");
          }
          axis.bus->retire_position_observation(axis.config.name, "disabled observation cancelled");
          axis.disabled_observation.clear(); axis.observation_schedule.clear();
        } else if (req->operation == 1) {
          require_ready(axis);
          if (!disabled_observation_eligible(axis, time) || axis.bus->position_observation_locked() ||
            axis.bus->position_observation_retiring()) {
            throw std::runtime_error("disabled observation requires fresh idle disabled MIT axis");
          }
          axis.disabled_observation.arm(req->client_id, time, req->duration);
        } else {throw std::invalid_argument("disabled observation permits ARM1 or CANCEL2 only");}
        response->success = true;
        response->message = "Read-only observation interval updated; no motor operation requested";
      } catch (const std::exception & error) {rejection(*response, error);}
    };
    axis.handlers[Request::OPERATION_RESULT] =''')
    replace('src/motor_node.cpp', '''  std::optional<PositionObservationIdentity> observation_identity(const Axis & axis, double time) const
  {
    if (axis.active_source.empty()''', '''  bool disabled_observation_eligible(const Axis & axis, double time) const
  {
    if (!allow_disabled_position_observation_ || !axis.transport->ready() ||
      !axis.transport->activity_available() || !axis.bus->ready() ||
      !axis.active_source.empty() || !axis.active_session.empty() || axis.task || axis.streamed_target ||
      axis.held_target || axis.applied_target_active || std::atomic_load(&axis.latest_target)) {return false;}
    const auto state = axis.bus->snapshot(axis.config.name, time);
    return state.phase == Phase::Disabled && state.feedback.status == 0 &&
      !state.host_fault && !state.device_fault && state.absolute_position_valid &&
      state.feedback_age >= 0 && state.feedback_age < axis.config.feedback_timeout && state.mode == Mode::Mit;
  }

  std::optional<PositionObservationIdentity> observation_identity(const Axis & axis, double time) const
  {
    if (axis.disabled_observation.active(time) && disabled_observation_eligible(axis, time)) {
      return PositionObservationIdentity{axis.disabled_observation.source(), "", 0,
        axis.disabled_observation.generation(), axis.transport->bus_epoch(), 80, true};
    }
    if (axis.active_source.empty()''')
    replace('src/motor_node.cpp', '''    if (native_position_observation_rate_ == 0) {return std::nullopt;}
    if (axis.bus->position_observation_locked()) {''', '''    if (native_position_observation_rate_ == 0) {return std::nullopt;}
    if (axis.disabled_observation.configured() &&
      (!axis.disabled_observation.active(time) || !disabled_observation_eligible(axis, time))) {
      axis.disabled_observation.clear();
    }
    if (axis.bus->position_observation_locked()) {
      axis.disabled_observation.clear();''')
    replace('src/motor_node.cpp', '''    double valid_until = std::numeric_limits<double>::infinity();''',
        '''    double valid_until = identity->disabled_read_only ? axis.disabled_observation.deadline() :
      std::numeric_limits<double>::infinity();''')
    replace('src/motor_node.cpp', '''    const PositionObservationContext context{epoch, expected.bus_epoch, expected.task, expected.source,
      expected.register_address};''', '''    const PositionObservationContext context{epoch, expected.bus_epoch, expected.task, expected.source,
      expected.register_address, expected.disabled_read_only,
      expected.disabled_read_only ? valid_until_ns : uint64_t{0}};''')
    shutil.copyfile(Path(__file__).with_name('disabled_position_observation.hpp'),
                    root / 'include/dm_motor_control/disabled_position_observation.hpp')
    return changes
