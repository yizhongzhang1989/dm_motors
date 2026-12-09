#include "build_info.hpp"
#include "../../bilateral/native_stream/plan.hpp"
#include "../core.hpp"
#include "../generated_config.hpp"
#include "../session_guard.hpp"
#include "discovery_guard.hpp"
#include <rmw/qos_profiles.h>
#include <dm_motor_interfaces/msg/motor_feedback.hpp>
#include <dm_motor_interfaces/msg/motor_state.hpp>
#include <can_bus/msg/status.hpp>
#include <openssl/evp.h>
#include <yaml-cpp/yaml.h>

#include <dm_motor_interfaces/msg/motor_setpoint.hpp>
#include <dm_motor_interfaces/msg/motor_request.hpp>
#include <rclcpp/rclcpp.hpp>

#include <cerrno>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <thread>

#include <fcntl.h>
#include <unistd.h>

namespace {
using Message = dm_motor_interfaces::msg::MotorSetpoint;
using Request = dm_motor_interfaces::msg::MotorRequest;
constexpr double period = 0.002;
constexpr double valid_for = 0.05;
constexpr uint64_t neutral_control_request_id = uint64_t{1} << 62;
volatile std::sig_atomic_t interrupted = 0;
void on_signal(int signal) { interrupted = signal; }
double mono() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
std::string json(const std::string &text) {
  std::ostringstream result;
  result << '"';
  for (const unsigned char c : text) {
    if (c == '"' || c == '\\') result << '\\' << c;
    else if (c < 32) result << "\\u" << std::hex << std::setw(4) << std::setfill('0') << unsigned(c);
    else result << c;
  }
  result << '"';
  return result.str();
}
struct JsonNumber { double value; };
std::ostream &operator<<(std::ostream &out, const JsonNumber &x) {
  if (std::isfinite(x.value)) return out << x.value;
  return out << "null"; // Invalid samples remain parseable and carry a fault label.
}

struct Options {
  std::string plan, client, commands, summary, ripple_config, config_sha, identity_file, identity_sha, mode, recorder_node;
  double ready_timeout{10}, arm_timeout{10}, go_timeout{30};
};
Options options(int argc, char **argv) {
  if ((argc - 1) % 2) throw std::runtime_error("Every option requires a value; see --help");
  Options out;
  std::map<std::string, std::string> values;
  for (int i = 1; i < argc; i += 2) {
    if (!values.emplace(argv[i], argv[i + 1]).second) throw std::runtime_error("Repeated option");
  }
  for (const auto &[key, value] : values) {
    if (key == "--plan") out.plan = value;
    else if (key == "--client") out.client = value;
    else if (key == "--commands") out.commands = value;
    else if (key == "--summary") out.summary = value;
    else if (key == "--ripple-config") out.ripple_config = value;
    else if (key == "--ripple-config-sha") out.config_sha = value;
    else if (key == "--session-identity") out.identity_file = value;
    else if (key == "--session-identity-sha") out.identity_sha = value;
    else if (key == "--mode") out.mode = value;
    else if (key == "--recorder-node") out.recorder_node = value;
    else if (key == "--ready-timeout") out.ready_timeout = rig_plan::number(value);
    else if (key == "--arm-timeout") out.arm_timeout = rig_plan::number(value);
    else if (key == "--go-timeout") out.go_timeout = rig_plan::number(value);
    else throw std::runtime_error("Unknown option: " + key);
  }
  if (out.plan.empty() || out.client.empty() || out.commands.empty() || out.summary.empty() ||
      out.ready_timeout <= 0 || out.arm_timeout <= 0 || out.go_timeout <= 0) {
    throw std::runtime_error("--plan, --client, --commands and --summary are required; timeouts must be positive");
  }
  if (std::filesystem::exists(out.commands) || std::filesystem::exists(out.summary) ||
      std::filesystem::absolute(out.commands).lexically_normal() ==
      std::filesystem::absolute(out.summary).lexically_normal()) {
    throw std::runtime_error("Existing or identical output paths refused");
  }
  if (out.ripple_config.empty() || out.config_sha.size() != 64 ||
      out.identity_file.empty() || out.identity_sha.size() != 64 ||
      (out.mode != "shadow" && out.mode != "apply") ||
      out.recorder_node != "rig_recorder_" + out.client)
    throw std::runtime_error("Explicit frozen config, session identity and shadow/apply mode required");
  return out;
}
std::string sha256(const std::string &path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("Cannot open hash input: " + path);
  std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> ctx(EVP_MD_CTX_new(), EVP_MD_CTX_free);
  if (!ctx || EVP_DigestInit_ex(ctx.get(), EVP_sha256(), nullptr) != 1)
    throw std::runtime_error("SHA256 initialization failed");
  char buffer[8192];
  while (input.read(buffer, sizeof(buffer)) || input.gcount())
    if (EVP_DigestUpdate(ctx.get(), buffer, static_cast<size_t>(input.gcount())) != 1)
      throw std::runtime_error("SHA256 update failed");
  if (!input.eof()) throw std::runtime_error("SHA256 read failed");
  unsigned char digest[EVP_MAX_MD_SIZE]; unsigned int size = 0;
  if (EVP_DigestFinal_ex(ctx.get(), digest, &size) != 1) throw std::runtime_error("SHA256 failed");
  std::ostringstream result; result << std::hex << std::setfill('0');
  for (unsigned int i = 0; i < size; ++i) result << std::setw(2) << unsigned(digest[i]);
  return result.str();
}
spatial_ripple::SessionIdentity read_identity(const Options &options) {
  if (sha256(options.ripple_config) != options.config_sha || options.config_sha != RIG_CONFIG_SHA256 ||
      options.config_sha != spatial_ripple::frozen_config_sha256)
    throw std::runtime_error("Frozen ripple config SHA mismatch");
  if (sha256(options.identity_file) != options.identity_sha) throw std::runtime_error("Session identity SHA mismatch");
  if (sha256(options.plan) != spatial_ripple::base_plan_sha256)
    throw std::runtime_error("Compile-pinned base plan SHA mismatch");
  const auto root = YAML::LoadFile(options.identity_file), m = root["mapping"];
  spatial_ripple::SessionIdentity x;
  x.source = root["source"].as<std::string>(); x.epoch = root["epoch"].as<std::uint64_t>();
  x.backend = root["backend"].as<std::string>(); x.port = root["port"].as<std::string>();
  x.bitrate = root["can_bitrate"].as<std::uint32_t>(); x.can_fd = root["can_fd"].as<bool>();
  x.mapping = {m["motor_id"].as<int>(), m["master_id"].as<int>(), m["mode"].as<int>(),
    m["direction"].as<double>(), m["simulated"].as<bool>(), m["software_offset"].as<double>(),
    m["pmax"].as<double>(), m["vmax"].as<double>(), m["tmax"].as<double>()};
  const double age = mono() - root["created"].as<double>();
  if (root["schema"].as<int>() != 2 || root["recorder_node"].as<std::string>() != options.recorder_node || x.source != options.client || !x.epoch ||
      !std::isfinite(age) || age < 0 || age > 30 || x.mapping.motor != 2 || x.mapping.mode != 1 ||
      x.mapping.simulated || x.mapping.direction != 1 || x.mapping.offset != 0 ||
      x.mapping.pmax != 12.5 || x.mapping.vmax != 50 || x.mapping.tmax != 10)
    throw std::runtime_error("Session identity not qualified for frozen B coordinate/map");
  if (root["plan_sha256"].as<std::string>() != sha256(options.plan))
    throw std::runtime_error("Session plan SHA mismatch");
  return x;
}
spatial_ripple::Mapping mapping(const dm_motor_interfaces::msg::MotorState &s) {
  return {s.motor_id, s.master_id, s.mode, s.direction, s.simulated,
    s.software_offset, s.pmax, s.vmax, s.tmax};
}
struct Axis {
  rclcpp::Publisher<Message>::SharedPtr publisher;
  rclcpp::Publisher<Request>::SharedPtr control;
  uint64_t sequence{}, arm_count{}, plan_count{}, neutral_count{};
  bool neutral_dds_acked{false};
  double last{}, max_gap{}, max_publish_duration{};
};

int run(const Options &config, const rig_plan::Plan &plan) {
  if (plan.axes.size() != 1 || plan.axes.count(2) != 1 || plan.duration != 15.1)
    throw std::runtime_error("Only the frozen 15.1 second B plan is allowed");
  const auto identity = read_identity(config);
  spatial_ripple::Config ripple_config;
  if (!spatial_ripple::frozen_config_matches(ripple_config))
    throw std::runtime_error("Compiled math differs from frozen configuration");
  spatial_ripple::Core core(ripple_config, 1);
  spatial_ripple::StateView state;
  spatial_ripple::BusView bus;
  std::uint64_t feedback_callbacks = 0, last_accepted_count = 0;
  std::uint64_t last_applied_sequence = 0;
  double last_accepted_rx = 0;
  bool ownership_seen = false;
  std::string context_fault;
  // ROS signal shutdown would invalidate publishers before neutralization.
  // The supervisor still owns explicit STOP and independent wire confirmation.
  rclcpp::init(0, nullptr, rclcpp::InitOptions{}, rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  std::signal(SIGPIPE, SIG_IGN);
  auto node = std::make_shared<rclcpp::Node>("rig_spatial_target_stream");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::map<int, Axis> axes;
  for (const auto &[axis, knots] : plan.axes) {
    (void)knots;
    auto publisher = node->create_publisher<Message>("/motor_" + std::to_string(axis) + "/target",
      rclcpp::QoS(1).reliable());
    auto control = node->create_publisher<Request>("/motor_" + std::to_string(axis) + "/control",
      rclcpp::QoS(1).reliable());
    axes.emplace(axis, Axis{publisher, control});
  }

  std::vector<char> log_buffer(4 * 1024 * 1024);
  std::ofstream log;
  log.rdbuf()->pubsetbuf(log_buffer.data(), static_cast<std::streamsize>(log_buffer.size()));
  log.open(config.commands);
  std::ofstream output(config.summary);
  log << std::setprecision(17);
  std::cout << std::setprecision(17);
  bool armed = false, started = false, finished = false, success = false;
  double arm_start = 0, start = 0, end = 0;
  std::string reason;
  std::vector<std::string> neutral_errors;
  auto state_sub = node->create_subscription<dm_motor_interfaces::msg::MotorState>(
    "/motor_2/state", rclcpp::QoS(1).best_effort(), [&](const dm_motor_interfaces::msg::MotorState &m) {
      state = {mapping(m), m.active_source, mono(), m.feedback_receive_time,
        m.ready, m.feedback_fresh, m.absolute_position_valid, m.output_inhibited,
        m.task_active, m.phase, m.status};
      last_applied_sequence = m.applied_target_sequence;
      log << "{\"event\":\"state_callback\",\"callback_time\":" << state.callback
          << ",\"feedback_rx\":" << JsonNumber{state.feedback_rx} << ",\"source\":" << json(state.source)
          << ",\"motor_id\":" << state.mapping.motor << ",\"master_id\":" << state.mapping.master
          << ",\"mode\":" << state.mapping.mode << ",\"direction\":" << state.mapping.direction
          << ",\"simulated\":" << (state.mapping.simulated ? "true" : "false")
          << ",\"software_offset\":" << JsonNumber{state.mapping.offset} << ",\"pmax\":" << state.mapping.pmax
          << ",\"vmax\":" << JsonNumber{state.mapping.vmax} << ",\"tmax\":" << state.mapping.tmax
          << ",\"ready\":" << (state.ready ? "true" : "false")
          << ",\"feedback_fresh\":" << (state.feedback_fresh ? "true" : "false")
          << ",\"absolute_valid\":" << (state.absolute_valid ? "true" : "false")
          << ",\"inhibited\":" << (state.inhibited ? "true" : "false")
          << ",\"task_active\":" << (state.task_active ? "true" : "false")
          << ",\"phase\":" << state.phase << ",\"status\":" << state.status
          << ",\"applied_target_sequence\":" << last_applied_sequence << "}\n";
      if (armed && state.source == identity.source && !state.inhibited) ownership_seen = true;
    });
  auto bus_sub = node->create_subscription<can_bus::msg::Status>("/can/main/status",
    rclcpp::QoS(1).best_effort(), [&](const can_bus::msg::Status &m) {
      bus = {m.epoch, m.backend, m.port, m.can_bitrate, m.can_fd, m.ready, m.endpoint_ready, mono()};
      log << "{\"event\":\"bus_callback\",\"callback_time\":" << bus.callback
          << ",\"epoch\":" << bus.epoch << ",\"backend\":" << json(bus.backend)
          << ",\"port\":" << json(bus.port) << ",\"can_bitrate\":" << bus.bitrate
          << ",\"can_fd\":" << (bus.can_fd ? "true" : "false")
          << ",\"ready\":" << (bus.ready ? "true" : "false")
          << ",\"endpoint_ready\":" << (bus.endpoint_ready ? "true" : "false") << "}\n";
    });
  auto feedback_sub = node->create_subscription<dm_motor_interfaces::msg::MotorFeedback>(
    "/motor_2/feedback", rclcpp::QoS(4096).reliable(), [&](const dm_motor_interfaces::msg::MotorFeedback &m) {
      const double available = mono(); ++feedback_callbacks;
      const auto issue = spatial_ripple::context_problem(identity, state, bus, available, armed, ownership_seen);
      const auto coordinate_issue = spatial_ripple::feedback_coordinate_problem(m.motor_id,
        m.absolute_position_valid, m.absolute_position, m.position, identity.mapping);
      bool accepted = false;
      if (!coordinate_issue.empty()) { context_fault = coordinate_issue; core.fail(spatial_ripple::Fault::InvalidFeedback); }
      else if (m.motor_id != 2) { core.fail(spatial_ripple::Fault::IdentityMismatch); }
      else if (issue.empty()) accepted = core.observe({m.feedback_count, m.receive_time, available, m.position, 1});
      else if (armed) { context_fault = issue; core.fail(spatial_ripple::Fault::External); }
      const bool new_sample = accepted && m.feedback_count > last_accepted_count;
      if (new_sample) { last_accepted_count = m.feedback_count; last_accepted_rx = m.receive_time; }
      log << "{\"event\":\"feedback_callback\",\"count\":" << m.feedback_count
          << ",\"receive_time\":" << JsonNumber{m.receive_time} << ",\"callback_time\":" << available
          << ",\"position\":" << JsonNumber{m.position} << ",\"absolute_position\":" << m.absolute_position
          << ",\"absolute_position_valid\":" << (m.absolute_position_valid ? "true" : "false")
          << ",\"coordinate_problem\":" << json(coordinate_issue) << ",\"applied_target_sequence\":" << m.applied_target_sequence
          << ",\"state_source\":" << json(state.source) << ",\"bus_epoch\":" << bus.epoch
          << ",\"context_problem\":" << json(issue) << ",\"accepted\":" << (accepted ? "true" : "false")
          << ",\"new_sample\":" << (new_sample ? "true" : "false") << "}\n";
    });
  std::string ready_recorder_gid;
  const auto recorder_barrier = [&](const char *stage) {
    const auto infos = node->get_subscriptions_info_by_topic("/motor_2/target");
    const auto pub_qos = axes.at(2).publisher->get_actual_qos().get_rmw_qos_profile();
    std::vector<spatial_ripple::TargetEndpoint> endpoints;
    for (const auto &info : infos) {
      std::ostringstream gid; gid << std::hex << std::setfill('0');
      for (const auto x : info.endpoint_gid()) gid << std::setw(2) << unsigned(x);
      const auto q = info.qos_profile().get_rmw_qos_profile();
      rmw_qos_compatibility_type_t compatible = RMW_QOS_COMPATIBILITY_ERROR;
      const bool checked = rmw_qos_profile_check_compatible(pub_qos, q, &compatible, nullptr, 0) == RMW_RET_OK;
      endpoints.push_back({info.node_name(), info.node_namespace(), info.topic_type(), gid.str(),
        checked && compatible == RMW_QOS_COMPATIBILITY_OK, int(q.reliability), int(q.durability), q.depth});
    }
    const auto matched = axes.at(2).publisher->get_subscription_count();
    auto check = spatial_ripple::recorder_discovery(endpoints, matched, config.recorder_node);
    if (!ready_recorder_gid.empty() && check.recorder_gid != ready_recorder_gid) {
      check.ready = false; check.reason = "recorder_gid_changed_after_ready";
    }
    log << "{\"event\":\"recorder_discovery\",\"stage\":" << json(stage)
        << ",\"time\":" << mono() << ",\"expected_node\":" << json(config.recorder_node)
        << ",\"expected_namespace\":\"/\",\"topic\":\"/motor_2/target\""
        << ",\"publisher_matched_count\":" << matched
        << ",\"compatible_endpoint_count\":" << check.compatible_count
        << ",\"recorder_count\":" << check.recorder_count << ",\"recorder_gid\":" << json(check.recorder_gid)
        << ",\"ready\":" << (check.ready ? "true" : "false") << ",\"reason\":" << json(check.reason)
        << ",\"endpoints\":[";
    bool first = true;
    for (const auto &e : endpoints) {
      if (!first) log << ',';
      first = false;
      log << "{\"node_name\":" << json(e.node_name) << ",\"node_namespace\":" << json(e.node_namespace)
          << ",\"type\":" << json(e.type) << ",\"gid\":" << json(e.gid)
          << ",\"qos_compatible\":" << (e.compatible ? "true" : "false")
          << ",\"reliability\":" << e.reliability << ",\"durability\":" << e.durability
          << ",\"depth\":" << e.depth << '}';
    }
    log << "]}\n";
    if (!log) throw std::runtime_error("discovery_log_failed");
    return check;
  };
  spatial_ripple::Step last_step;
  double step_time = 0;
  bool have_step = false;

  const auto publish = [&](int id, const rig_plan::Target &target, double sample_elapsed,
      bool neutral, bool preparing = false) {
    auto &axis = axes.at(id);
    Message message;
    message.header.stamp = node->now();
    message.client_id = config.client;
    message.sequence = neutral ? axis.sequence : ++axis.sequence;
    message.request_id = message.sequence;
    message.valid_for = valid_for;
    message.hold_until_lease_expiry = false;
    message.target.mode = 1;
    message.target.position = target.position;
    message.target.velocity = target.velocity;
    message.target.kp = target.kp;
    message.target.kd = target.kd;
    message.target.torque = target.torque;
    Request withdrawal;
    if (neutral) {
      withdrawal.header = message.header;
      withdrawal.client_id = config.client;
      withdrawal.request_id = neutral_control_request_id;
      withdrawal.valid_for = valid_for;
      withdrawal.kind = Request::OPERATION;
      withdrawal.operation = Request::NEUTRAL;
    }
    const double before = mono();
    if (neutral) axis.control->publish(withdrawal);
    else axis.publisher->publish(message);
    const double after = mono();
    if (axis.last > 0) axis.max_gap = std::max(axis.max_gap, before - axis.last);
    axis.last = before;
    axis.max_publish_duration = std::max(axis.max_publish_duration, after - before);
    if (neutral) ++axis.neutral_count;
    else if (preparing) ++axis.arm_count;
    else ++axis.plan_count;
    if (!neutral && started && (after - before > ripple_config.step_gap_limit ||
        after - last_step.feedback.receive_time > ripple_config.feedback_age_limit)) {
      core.fail(spatial_ripple::Fault::External);
      context_fault = "publish_duration_or_postpublish_source_age";
    }
    log << "{\"axis\":" << id << ",\"sequence\":" << message.sequence
        << ",\"request_id\":" << (neutral ? withdrawal.request_id : message.request_id)
        << ",\"message_type\":" << (neutral ? "\"MotorRequest\"" : "\"MotorSetpoint\"")
        << ",\"operation\":" << (neutral ? int(Request::NEUTRAL) : 0)
        << ",\"source\":" << json(config.client)
        << ",\"elapsed\":" << (started ? before - start : 0)
        << ",\"arm_elapsed\":" << (armed ? before - arm_start : 0)
        << ",\"sample_elapsed\":" << sample_elapsed
        << ",\"monotonic_before\":" << before << ",\"monotonic_after\":" << after
        << ",\"publish_duration\":" << after - before
        << ",\"stamp_sec\":" << message.header.stamp.sec
        << ",\"stamp_nanosec\":" << message.header.stamp.nanosec
        << ",\"mode\":1,\"position\":" << target.position << ",\"velocity\":" << target.velocity
        << ",\"kp\":" << target.kp << ",\"kd\":" << target.kd << ",\"torque\":" << target.torque
        << ",\"valid_for\":" << valid_for << ",\"hold_until_lease_expiry\":false,\"phase\":"
        << (neutral ? "\"neutral\"" : preparing ? "\"arming\"" : "\"plan\"")
        << ",\"recorder_node\":" << json(config.recorder_node) << ",\"recorder_endpoint_gid\":" << json(ready_recorder_gid)
    << ",\"ripple_mode\":" << json(config.mode) << ",\"session_identity_sha256\":" << json(config.identity_sha)
        << ",\"state_source\":" << json(state.source) << ",\"state_callback\":" << state.callback
        << ",\"state_feedback_rx\":" << JsonNumber{state.feedback_rx} << ",\"bus_epoch\":" << bus.epoch
        << ",\"bus_callback\":" << JsonNumber{bus.callback} << ",\"state_applied_sequence\":" << last_applied_sequence;
    if (have_step && !neutral && !preparing) {
      log << ",\"step_time\":" << step_time << ",\"feedback_count\":" << last_step.feedback.count
          << ",\"feedback_rx\":" << last_step.feedback.receive_time
          << ",\"feedback_callback\":" << last_step.feedback.callback_time
          << ",\"source_age\":" << last_step.source_age
          << ",\"raw_phase_position\":" << last_step.raw_phase_position
          << ",\"advanced_phase_position\":" << last_step.advanced_phase_position
          << ",\"envelope\":" << last_step.envelope
          << ",\"shadow_unwindowed\":" << last_step.shadow_unwindowed
          << ",\"shadow_windowed\":" << last_step.shadow_windowed
          << ",\"rounded_code\":" << last_step.rounded_code
          << ",\"candidate_code\":" << last_step.candidate_code
          << ",\"applied_code\":" << last_step.applied_code
          << ",\"clipped\":" << (last_step.clipped ? "true" : "false");
    }
    log << "}\n";
    if (!log) throw std::runtime_error("command_log_write_failed");
  };

  const int original_flags = fcntl(STDIN_FILENO, F_GETFL);
  try {
    if (!log) throw std::runtime_error("command_log_open_failed");
    if (!output) throw std::runtime_error("summary_open_failed");
    if (original_flags < 0 || fcntl(STDIN_FILENO, F_SETFL, original_flags | O_NONBLOCK) < 0) {
      throw std::runtime_error("stdin_nonblocking_failed");
    }
    rig_plan::InputGate gate;
    const double boot = mono();
    double ready_at = 0, next_tick = 0;
    bool ready = false, enabled_ready = false, control_ready = false;
    while (!finished) {
      executor.spin_some();
      if (interrupted || !rclcpp::ok()) {
        reason = interrupted ? "signal_" + std::to_string(interrupted) : "ros_shutdown";
        break;
      }
      if (!ready) {
        ready = std::all_of(axes.begin(), axes.end(), [](const auto &entry) {
          return entry.second.publisher->get_subscription_count() > 0 &&
                 entry.second.control->get_subscription_count() > 0;
        });
        ready = ready && spatial_ripple::context_problem(identity, state, bus, mono(), false, false).empty()
          && last_accepted_count > 0 && mono() - last_accepted_rx <= ripple_config.feedback_age_limit
          && core.fault() == spatial_ripple::Fault::None;
        if (ready) {
          const auto discovery = recorder_barrier("before_ready");
          ready = discovery.ready;
          if (ready) ready_recorder_gid = discovery.recorder_gid;
        }
        if (ready) {
          ready_at = mono();
          std::cout << "{\"type\":\"READY\",\"client_id\":" << json(config.client)
                    << ",\"duration\":" << plan.duration << ",\"axes\":[";
          bool first = true;
          for (const auto &[id, axis] : axes) {
            (void)axis;
            if (!first) std::cout << ',';
            first = false;
            std::cout << id;
          }
          std::cout << "]}" << std::endl;
        }
      }
      if (ready && !enabled_ready &&
          spatial_ripple::context_problem(identity, state, bus, mono(), true, false).empty() &&
          last_accepted_count > 0 && mono() - last_accepted_rx <= ripple_config.feedback_age_limit) {
        enabled_ready = true;
        std::cout << "{\"type\":\"ENABLED_READY\",\"time\":" << mono() << "}" << std::endl;
      }
      char buffer[128];
      const auto count = read(STDIN_FILENO, buffer, sizeof(buffer));
      rig_plan::InputEvent event;
      if (count == 0) event = gate.eof();
      else if (count > 0) event = gate.feed(std::string(buffer, static_cast<size_t>(count)), ready);
      else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        throw std::runtime_error("stdin_read_failed");
      }
      if (event.kind == rig_plan::InputKind::Abort || event.kind == rig_plan::InputKind::Failure) {
        reason = event.reason;
        break;
      }
      if (event.kind == rig_plan::InputKind::Arm) {
        if (!enabled_ready) throw std::runtime_error("ARM requires producer ENABLED_READY");
        if (!recorder_barrier("before_arm").ready)
          throw std::runtime_error("ARM requires matching recorder endpoint");
        armed = true;
        arm_start = mono();
        next_tick = arm_start;
        std::cout << "{\"type\":\"ARMED\",\"armed\":" << arm_start << "}" << std::endl;
      }
      if (event.kind == rig_plan::InputKind::Start) {
        start = mono();
        if (!control_ready || !spatial_ripple::context_problem(identity, state, bus, start, true, true).empty())
          throw std::runtime_error("GO requires fresh producer CONTROL_READY context");
        if (!core.start(start)) throw std::runtime_error(spatial_ripple::fault_name(core.fault()));
        started = true;
        next_tick = start;
        std::cout << "{\"type\":\"START\",\"started\":" << start << "}" << std::endl;
      }
      const double now = mono();
      if (armed) {
        const auto issue = spatial_ripple::context_problem(identity, state, bus, now, true, ownership_seen);
        if (!issue.empty()) { context_fault = issue; core.fail(spatial_ripple::Fault::External); }
        if (core.fault() != spatial_ripple::Fault::None)
          throw std::runtime_error(context_fault.empty() ? spatial_ripple::fault_name(core.fault()) : context_fault);
        if (!control_ready && ownership_seen && last_accepted_count > 0 &&
            now - last_accepted_rx <= ripple_config.feedback_age_limit) {
          control_ready = true;
          std::cout << "{\"type\":\"CONTROL_READY\",\"time\":" << now << "}" << std::endl;
        }
      }
      if (!ready && now - boot >= config.ready_timeout) {
        reason = "discovery_timeout";
        break;
      }
      if (ready && !armed && now - ready_at >= config.arm_timeout) {
        reason = "arm_timeout";
        break;
      }
      if (armed && !started && now - arm_start >= config.go_timeout) {
        reason = "go_timeout_while_arming";
        break;
      }
      if (armed && now >= next_tick) {
        const double elapsed = started ? now - start : 0;
        if (started && elapsed >= plan.duration) {
          // End-of-tail is still inside the live guard contract. A final stall
          // or stale sample must not be hidden by the completion branch.
          const auto final_base = plan.sample(2, elapsed);
          const auto final_step = core.sample(now, {final_base.position, final_base.velocity,
              final_base.kp, final_base.kd, final_base.torque}, config.mode == "apply");
          log << "{\"event\":\"terminal_step\",\"step_time\":" << now
              << ",\"elapsed\":" << elapsed << ",\"feedback_count\":" << final_step.feedback.count
              << ",\"feedback_rx\":" << final_step.feedback.receive_time
              << ",\"feedback_callback\":" << final_step.feedback.callback_time
              << ",\"source_age\":" << final_step.source_age
              << ",\"fault\":" << json(spatial_ripple::fault_name(final_step.fault)) << "}\n";
          if (final_step.fault != spatial_ripple::Fault::None)
            throw std::runtime_error(spatial_ripple::fault_name(final_step.fault));
          success = true;
          finished = true;
          reason = "completed";
        } else {
          for (const auto &[id, axis] : axes) {
            (void)axis;
            const auto base = plan.sample(id, elapsed);
            if (started) {
              step_time = now;
              last_step = core.sample(now, {base.position, base.velocity, base.kp, base.kd, base.torque}, config.mode == "apply");
              have_step = true;
              if (last_step.fault != spatial_ripple::Fault::None)
                throw std::runtime_error(spatial_ripple::fault_name(last_step.fault));
              const auto &t = last_step.target;
              publish(id, {t.position, t.velocity, t.kp, t.kd, t.torque}, elapsed, false);
              if (core.fault() != spatial_ripple::Fault::None) throw std::runtime_error(context_fault);
            } else publish(id, base, elapsed, false, true);
          }
          // Missed ticks are logged as gaps, never replayed in a catch-up burst.
          const double clock_origin = started ? start : arm_start;
          next_tick = clock_origin + (std::floor((mono() - clock_origin) / period) + 1) * period;
        }
      }
      if (!finished) std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
  } catch (const std::exception &error) {
    success = false;
    reason = error.what();
  }
  end = mono();
  // Withdraw only this stream's source on every termination path, even before
  // GO. A zero target here could replace a newer owner's effort; source-scoped
  // NEUTRAL is a no-op for unrelated active sources. Never enable/disable.
  for (const auto &[id, axis] : axes) {
    (void)axis;
    try { publish(id, {}, started ? end - start : 0, true); }
    catch (const std::exception &error) {
      success = false;
      neutral_errors.push_back("axis " + std::to_string(id) + ": " + error.what());
    }
  }
  // publish() may only enqueue in the middleware. Do not tear down the context
  // before the final source withdrawal reaches matched reliable subscribers.
  // DDS acknowledgement is not evidence that the driver/CAN applied it.
  for (auto &[id, axis] : axes) {
    try {
      axis.neutral_dds_acked = axis.neutral_count > 0 && axis.control->get_subscription_count() > 0 &&
        axis.control->wait_for_all_acked(std::chrono::milliseconds(200));
      if (!axis.neutral_dds_acked) throw std::runtime_error("neutral DDS acknowledgement unavailable");
    } catch (const std::exception &error) {
      success = false;
      neutral_errors.push_back("axis " + std::to_string(id) + ": " + error.what());
    }
  }
  if (!neutral_errors.empty()) reason += "; neutral_publish_or_log_failed";
  if (original_flags >= 0) fcntl(STDIN_FILENO, F_SETFL, original_flags);
  log.close();
  if (!log) { success = false; reason += "; command_log_finalize_failed"; }
  double max_gap = 0, max_publish_duration = 0;
  uint64_t commands = 0;
  std::ostringstream summary;
  summary << std::setprecision(17) << "{\"success\":" << (success ? "true" : "false")
    << ",\"reason\":" << json(reason) << ",\"source\":" << json(config.client)
    << ",\"plan\":" << json(config.plan) << ",\"planned_duration\":" << plan.duration
    << ",\"armed\":" << arm_start << ",\"arming_duration\":" << (armed ? (started ? start : end) - arm_start : 0)
    << ",\"started\":" << start << ",\"ended\":" << end
    << ",\"actual_duration\":" << (started ? end - start : 0)
    << ",\"frequency_hz\":500,\"valid_for\":" << valid_for
    << ",\"neutral_control_request_id\":" << neutral_control_request_id
    << ",\"recorder_node\":" << json(config.recorder_node) << ",\"recorder_endpoint_gid\":" << json(ready_recorder_gid)
    << ",\"ripple_mode\":" << json(config.mode) << ",\"config_sha256\":" << json(config.config_sha)
    << ",\"session_identity_sha256\":" << json(config.identity_sha) << ",\"feedback_callbacks\":" << feedback_callbacks
    << ",\"core_sha256\":\"" << RIG_CORE_SHA256 << "\",\"source_sha256\":\"" << RIG_SOURCE_SHA256
    << "\",\"plan_header_sha256\":\"" << RIG_PLAN_HEADER_SHA256
    << "\",\"cmake_sha256\":\"" << RIG_CMAKE_SHA256 << "\",\"axes\":{";
  bool first = true;
  for (const auto &[id, axis] : axes) {
    if (!first) summary << ',';
    first = false;
    summary << json(std::to_string(id)) << ":{\"commands\":" << axis.arm_count + axis.plan_count + axis.neutral_count
      << ",\"arm_commands\":" << axis.arm_count
      << ",\"plan_commands\":" << axis.plan_count << ",\"neutral_commands\":" << axis.neutral_count
      << ",\"neutral_dds_acked\":" << (axis.neutral_dds_acked ? "true" : "false")
      << ",\"last_sequence\":" << axis.sequence << ",\"max_gap\":" << axis.max_gap
      << ",\"max_publish_duration\":" << axis.max_publish_duration << '}';
    commands += axis.arm_count + axis.plan_count + axis.neutral_count;
    max_gap = std::max(max_gap, axis.max_gap);
    max_publish_duration = std::max(max_publish_duration, axis.max_publish_duration);
  }
  summary << "},\"commands\":" << commands << ",\"max_gap\":" << max_gap
    << ",\"max_publish_duration\":" << max_publish_duration << ",\"neutral_errors\":[";
  first = true;
  for (const auto &error : neutral_errors) {
    if (!first) summary << ',';
    first = false;
    summary << json(error);
  }
  summary << "]}";
  output << summary.str() << '\n';
  output.close();
  if (!output) { success = false; reason += "; summary_finalize_failed"; }
  std::cout << "{\"type\":\"DONE\",\"success\":" << (success ? "true" : "false")
    << ",\"reason\":" << json(reason) << ",\"commands\":" << commands
    << ",\"max_gap\":" << max_gap << "}" << std::endl;
  rclcpp::shutdown();
  return success ? 0 : 1;
}
}  // namespace

int main(int argc, char **argv) {
  if (argc == 2 && std::string(argv[1]) == "--build-info") {
    std::cout << "{\"source\":\"stream.cpp\",\"config_sha256\":\"" << RIG_CONFIG_SHA256
      << "\",\"generated_config_sha256\":\"" << RIG_GENERATED_SHA256
      << "\",\"base_plan_sha256\":\"" << RIG_BASE_SHA256
      << "\",\"discovery_guard_sha256\":\"" << RIG_DISCOVERY_SHA256
      << "\",\"core_sha256\":\"" << RIG_CORE_SHA256 << "\",\"guard_sha256\":\"" << RIG_GUARD_SHA256
      << "\",\"source_sha256\":\"" << RIG_SOURCE_SHA256
      << "\",\"plan_header_sha256\":\"" << RIG_PLAN_HEADER_SHA256
      << "\",\"cmake_sha256\":\"" << RIG_CMAKE_SHA256
      << "\",\"compiler_id\":\"" << RIG_COMPILER_ID
      << "\",\"compiler_version\":\"" << RIG_COMPILER_VERSION
      << "\",\"build_type\":\"" << RIG_BUILD_TYPE << "\"}\n";
    return 0;
  }
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::cout << "Usage: rig_spatial_stream --plan plan.csv --client ID --commands commands.jsonl "
      "--summary summary.json --ripple-config FILE --ripple-config-sha SHA --session-identity FILE "
      "--session-identity-sha SHA --mode shadow|apply --recorder-node NAME [--ready-timeout 10] [--arm-timeout 10] [--go-timeout 30]\n"
      "CSV: time,axis,position,velocity,kp,kd,torque; axes 1/2/3, radians/rad/s/Nm.\n"
      "Each axis starts at 0, times strictly increase, final times agree. Last rows define "
      "duration; their target values are never sent. Intermediate rows use zero-order hold.\n"
      "Each initial target must have velocity=torque=0. After READY send ARM\\n to repeat that target.\n"
      "READY/ARMED are producer states, not proof of driver delivery. The supervisor must verify actual applied wire output.\n"
      "After that verification, GO\\n starts elapsed=0 with continuous sequence numbers. No GO means no trajectory advance.\n"
      "ABORT\\n, EOF or handshake timeout terminates with failure.\n"
      "Every termination sends source-scoped NEUTRAL requests. No enable/disable operation is sent.\n"
      "Use a fresh client ID per run; neutral_control_request_id=4611686018427387904.\n"
      "A supervisor sharing that source must use a higher control request ID for later cleanup.\n"
      "The supervisor validates native physical ranges, enables, records feedback and explicitly stops.\n";
    return 0;
  }
  try {
    const auto config = options(argc, argv);
    std::ifstream input(config.plan);
    if (!input) throw std::runtime_error("Cannot open plan");
    const auto plan = rig_plan::parse(input);
    return run(config, plan);
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
