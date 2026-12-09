#include "plan_build_info.hpp"
#include "plan.hpp"
#include "moving_unloaded_stream_gate.hpp"
#include "finite_loading_inputs.hpp"
#include "adaptive_loading_amplitude.hpp"
#include "finite_loading_publish_window.hpp"
#include "finite_loading_progress_gate.hpp"
#include "finite_loading_torque_probe.hpp"
#include <can_bus/msg/tx_completion.hpp>
#include <optional>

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
using LoadingCache=surface_research::FiniteLoadingSnapshotCache;
using LoadingAmplitude=surface_research::AdaptiveLoadingAmplitude;
uint64_t mono_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
std::array<uint8_t,8> native_frame(const rig_plan::Target& t, bool torque_phase=false) {
  const auto code=[](double x,double lo,double hi,unsigned bits) {
    if(!std::isfinite(x) || x<lo || x>hi)throw std::runtime_error("loading_target_range");
    return static_cast<unsigned>((x-lo)/(hi-lo)*((1u<<bits)-1));
  };
  const auto p=code(t.position,-12.5,12.5,16),v=code(t.velocity,-50,50,12),
    kp=code(t.kp,0,500,12),kd=code(t.kd,0,5,12),ff=code(t.torque,-10,10,12);
  if(kp!=(torque_phase?0u:164u) || kd!=327 || v!=2047)
    throw std::runtime_error("loading_native_P_D_V_changed");
  return {uint8_t(p>>8),uint8_t(p),uint8_t(v>>4),uint8_t((v<<4)|(kp>>8)),
    uint8_t(kp),uint8_t(kd>>4),uint8_t((kd<<4)|(ff>>8)),uint8_t(ff)};
}
struct LoadingRow {
  LoadingCache::Pair inputs;
  LoadingAmplitude::Output adapted;
  double elapsed{},base{},proposed_effort{},before{},after{};
  uint64_t sequence{};
  double requested{},probe_seed{};
  bool probe_enabled{};
  surface_research::FiniteLoadingProgressGate::Output progress;
  surface_research::FiniteLoadingTorqueProbe::Output probe;
};
void write_snapshot(std::ostream& out,const LoadingCache::Snapshot& s) {
  const auto& e=s.event;const auto& c=e.context;
  out<<"{\"dispatch\":"<<e.dispatch<<",\"delivery\":"<<e.delivery
    <<",\"completed\":"<<e.completed<<",\"source\":"<<json(c.source_id)
    <<",\"token\":"<<json(e.token)<<",\"epoch\":"<<e.epoch
    <<",\"publisher\":"<<json(c.publisher_id)<<",\"lifecycle\":"<<c.lifecycle
    <<",\"source_sequence\":"<<c.source_sequence<<",\"source_stamp_ns\":"<<c.source_stamp_ns
    <<",\"accepted\":"<<c.accepted_steady<<",\"valid_until\":"<<c.valid_until_steady
    <<",\"prepared\":"<<c.prepared_steady<<",\"feedback_received\":"<<c.feedback_received_steady
    <<",\"feedback_count\":"<<c.feedback_count<<",\"native_position\":"<<c.feedback_position
    <<",\"absolute_position\":"<<c.feedback_absolute_position<<",\"velocity\":"<<c.feedback_velocity
    <<",\"full_input\":"<<s.full_input<<",\"frame\":[";
  for(size_t i=0;i<8;++i){if(i)out<<',';out<<unsigned(e.bytes[i]);}out<<"]}";
}
void write_loading_trace(std::ostream& out,const std::vector<LoadingRow>& rows) {
  out<<std::setprecision(17);
  for(const auto& r:rows) {
    const auto& a=r.adapted;const auto& o=a.observed;
    out<<"{\"sequence\":"<<r.sequence<<",\"now_ns\":"<<r.inputs.now
      <<",\"latest_dispatch\":"<<r.inputs.latest_dispatch<<",\"latest_delivery\":"<<r.inputs.latest_delivery
      <<",\"sample_elapsed\":"<<r.elapsed<<",\"base\":"<<r.base
      <<",\"requested\":"<<r.requested<<",\"amplitude\":"<<a.amplitude
      <<",\"learning\":"<<(a.learning?"true":"false")<<",\"direction\":"<<a.direction
      <<",\"learning_target\":"<<a.learning_target<<",\"progress_a\":"<<a.progress_a
      <<",\"progress_c\":"<<a.progress_c<<",\"observed_raw\":"<<o.raw
      <<",\"observed_bounded\":"<<o.bounded<<",\"acceleration_a\":"<<o.acceleration_a
      <<",\"acceleration_c\":"<<o.acceleration_c<<",\"filtered_drive\":"<<o.filtered_drive
      <<",\"proposed_effort_at_snapshot\":"<<r.proposed_effort
      <<",\"monotonic_before\":"<<r.before<<",\"monotonic_after\":"<<r.after<<",\"A\":";
    write_snapshot(out,r.inputs.a);out<<",\"C\":";write_snapshot(out,r.inputs.c);
    if(r.probe_enabled) {
      const auto& p=r.progress;
      out<<",\"torque_probe\":{\"enabled\":true,\"entered\":"<<(p.entered?"true":"false")
        <<",\"eligible\":"<<(p.eligible?"true":"false")<<",\"entry_elapsed\":"<<p.entry_elapsed
        <<",\"span\":"<<p.span<<",\"distinct_pairs\":"<<p.distinct_pairs
        <<",\"progress20_a\":"<<p.progress_a<<",\"progress20_c\":"<<p.progress_c
        <<",\"window_a\":"<<p.window_a<<",\"window_c\":"<<p.window_c
        <<",\"snapshot_p_plus_ff\":"<<r.probe_seed<<",\"entry_ff\":"<<r.probe.entry_ff
        <<",\"amplitude_requested\":"<<a.requested<<",\"native_kp_code\":"<<(p.entered?0:164)<<'}';
    }
    out<<"}\n";
  }
}
struct Options {
  std::string plan, client, commands, summary;
  uint64_t loading_epoch{};
  std::string loading_a_source,loading_a_token,loading_c_token,loading_trace;
  bool loading_torque_probe{};
  bool adaptive() const { return loading_epoch!=0; }
  double ready_timeout{10}, arm_timeout{10}, go_timeout{30};
  size_t required_target_readers{4};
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
    else if (key == "--loading-epoch") {
      if(value.empty() || value.find_first_not_of("0123456789")!=std::string::npos)
        throw std::runtime_error("Invalid loading epoch");
      size_t used=0;out.loading_epoch=std::stoull(value,&used);
      if(!out.loading_epoch || used!=value.size())throw std::runtime_error("Invalid loading epoch");
    }
    else if (key == "--loading-a-source") out.loading_a_source=value;
    else if (key == "--loading-a-token") out.loading_a_token=value;
    else if (key == "--loading-c-token") out.loading_c_token=value;
    else if (key == "--loading-trace") out.loading_trace=value;
    else if (key == "--loading-torque-probe") {
      if(value!="0" && value!="1")throw std::runtime_error("Loading torque probe requires 0 or 1");
      out.loading_torque_probe=value=="1";
    }
    else if (key == "--ready-timeout") out.ready_timeout = rig_plan::number(value);
    else if (key == "--arm-timeout") out.arm_timeout = rig_plan::number(value);
    else if (key == "--go-timeout") out.go_timeout = rig_plan::number(value);
    else if (key == "--required-target-readers") {
      if (value != "4") throw std::runtime_error("Fixed26 release requires exactly four target readers");
      out.required_target_readers = value == "4" ? 4 : 3;
    }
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
  const bool any_loading=out.loading_torque_probe || out.adaptive() || !out.loading_a_source.empty() || !out.loading_a_token.empty() ||
    !out.loading_c_token.empty() || !out.loading_trace.empty();
  if(any_loading && (!out.adaptive() || out.loading_a_source.empty() || out.loading_a_token.empty() ||
      out.loading_c_token.empty() || out.loading_trace.empty()))
    throw std::runtime_error("All five loading binding/trace options are required together");
  if(out.adaptive()) {
    const auto trace=std::filesystem::absolute(out.loading_trace).lexically_normal();
    if(std::filesystem::exists(trace) || trace==std::filesystem::absolute(out.commands).lexically_normal() ||
       trace==std::filesystem::absolute(out.summary).lexically_normal())
      throw std::runtime_error("Existing or colliding loading trace refused");
    (void)LoadingCache({out.loading_epoch,out.loading_a_source,out.client,out.loading_a_token,out.loading_c_token});
  }
  return out;
}
struct Axis {
  rclcpp::Publisher<Message>::SharedPtr publisher;
  rclcpp::Publisher<Request>::SharedPtr control;
  uint64_t sequence{}, probe_count{}, arm_count{}, plan_count{}, neutral_count{};
  bool neutral_dds_acked{false};
  double last{}, max_gap{}, max_publish_duration{};
  size_t target_readers{}, control_readers{};
};

int run(const Options &config, const rig_plan::Plan &plan) {
  // ROS signal shutdown would invalidate publishers before neutralization.
  // The supervisor still owns explicit STOP and independent wire confirmation.
  rclcpp::init(0, nullptr, rclcpp::InitOptions{}, rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  std::signal(SIGPIPE, SIG_IGN);
  auto node = std::make_shared<rclcpp::Node>("rig_planned_target_stream");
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

  using Completion=can_bus::msg::TxCompletion;
  rclcpp::Subscription<Completion>::SharedPtr loading_subscription;
  std::unique_ptr<LoadingCache> loading_cache;
  LoadingAmplitude loading_amplitude;
  surface_research::FiniteLoadingProgressGate loading_progress_gate;
  surface_research::FiniteLoadingTorqueProbe loading_torque_probe;
  std::vector<LoadingRow> loading_rows;
  std::ofstream loading_trace;
  uint64_t maximum_receive_work_ns=0,loading_completions=0,loading_late_ticks_held=0;
  if(config.adaptive()) {
    loading_cache=std::make_unique<LoadingCache>(LoadingCache::Binding{
      config.loading_epoch,config.loading_a_source,config.client,config.loading_a_token,config.loading_c_token});
    loading_subscription=node->create_subscription<Completion>("/can/main/tx_completed",
      rclcpp::QoS(8192).reliable(),[](Completion::ConstSharedPtr){});
    loading_rows.reserve(13001);
    loading_trace.open(config.loading_trace);
  }
  const auto drain_loading=[&] {
    const auto begin=mono_ns();Completion completion;rclcpp::MessageInfo info;
    for(unsigned count=0;count<32 && mono_ns()-begin<400000;++count) {
      if(!loading_subscription->take(completion,info))break;
      const auto delivery=mono_ns();
      loading_cache->observe(LoadingCache::from_message(completion,delivery),axes.at(3).sequence);
      ++loading_completions;
    }
    maximum_receive_work_ns=std::max(maximum_receive_work_ns,mono_ns()-begin);
  };

  std::vector<char> log_buffer(4 * 1024 * 1024);
  std::ofstream log;
  log.rdbuf()->pubsetbuf(log_buffer.data(), static_cast<std::streamsize>(log_buffer.size()));
  log.open(config.commands);
  std::ofstream output(config.summary);
  log << std::setprecision(17);
  std::cout << std::setprecision(17);
  bool armed = false, started = false, finished = false, success = false;
  double arm_start = 0, start = 0, end = 0;
  double release_trigger = 0, release_received = 0;
  std::string reason;
  std::vector<std::string> neutral_errors;

  const auto publish = [&](int id, rig_plan::Target target, double sample_elapsed,
      bool neutral, bool preparing = false, bool probing = false) {
    auto &axis = axes.at(id);
    if(neutral && config.loading_torque_probe) {
      loading_progress_gate.withdraw();
      loading_torque_probe.withdraw();
    }
    std::optional<LoadingRow> loading_row;
    if(loading_cache && started && !neutral) {
      if(loading_rows.size()>=13001)throw std::runtime_error("loading_trace_storage_bound");
      const auto now_ns=mono_ns();
      auto inputs=loading_cache->pair(now_ns);
      const auto& a=inputs.a.event.context;const auto& c=inputs.c.event.context;
      const auto adapted=loading_amplitude.update(now_ns*1e-9,a.feedback_received_steady*1e-9,
        c.feedback_received_steady*1e-9,a.feedback_absolute_position,c.feedback_absolute_position,
        inputs.a.full_input,inputs.c.full_input,sample_elapsed,target.torque);
      const double base=target.torque;target.torque=adapted.requested;
      surface_research::FiniteLoadingProgressGate::Output progress;
      surface_research::FiniteLoadingTorqueProbe::Output probe;
      double seed=0.;
      if(config.loading_torque_probe) {
        progress=loading_progress_gate.update(now_ns*1e-9,sample_elapsed,
          a.feedback_received_steady*1e-9,c.feedback_received_steady*1e-9,
          a.feedback_count,c.feedback_count,a.feedback_velocity+50./4095.,c.feedback_velocity+50./4095.,
          adapted.progress_a,adapted.progress_c,a.feedback_absolute_position,c.feedback_absolute_position);
        if(progress.entered) {
          const auto old=LoadingCache::decode(inputs.c.event.bytes);
          seed=old.torque+old.kp*(old.position-c.feedback_position);
          probe=loading_torque_probe.update(now_ns*1e-9,1.+(sample_elapsed-progress.entry_elapsed),seed);
          target.kp=0.;target.torque=probe.torque;
        }
      }
      const double proposed=LoadingCache::effort(LoadingCache::decode(native_frame(target,progress.entered)),
        c.feedback_position,c.feedback_velocity);
      // This is an estimate at an already received snapshot. The independent
      // physical monitor remains necessary; no future torque bound is claimed.
      if(!std::isfinite(proposed) || std::abs(proposed)>.8)
        throw std::runtime_error("loading_proposed_snapshot_effort");
      loading_row=LoadingRow{std::move(inputs),adapted,sample_elapsed,base,proposed,0,0,0,
        target.torque,seed,config.loading_torque_probe,progress,probe};
    }
    Message message;
    message.header.stamp = node->now();
    message.client_id = config.client;
    message.sequence = neutral ? axis.sequence : axis.sequence+1;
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
    if(loading_row) (void)loading_cache->pair(mono_ns());
    const double before = mono();
    // Recheck immediately before the publish call, after message construction.
    // Crossing the endpoint here is a failed run, followed by source withdrawal.
    if (!neutral && started && before >= start + 26.)
      throw std::runtime_error("target_publish_crossed_fixed_endpoint");
    if(loading_row && !surface_research::FiniteLoadingPublishWindow::may_begin(start,before)) {
      ++loading_late_ticks_held;
      return Message{}; // No publication/sequence consumption; original endpoint still owns NEUTRAL.
    }
    if(!neutral) ++axis.sequence;
    if (neutral) axis.control->publish(withdrawal);
    else axis.publisher->publish(message);
    const double after = mono();
    if(loading_row) {
      loading_row->sequence=message.sequence;loading_row->before=before;loading_row->after=after;
      loading_rows.push_back(std::move(*loading_row));
    }
    // The disabled probe/drain interval is not a gap in the 500 Hz stream.
    if (!probing) {
      if (axis.last > 0) axis.max_gap = std::max(axis.max_gap, before - axis.last);
      axis.last = before;
      axis.max_publish_duration = std::max(axis.max_publish_duration, after - before);
    }
    if (neutral) ++axis.neutral_count;
    else if (probing) ++axis.probe_count;
    else if (preparing) ++axis.arm_count;
    else ++axis.plan_count;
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
        << (neutral ? "\"neutral\"" : probing ? "\"probe\"" : preparing ? "\"arming\"" : "\"plan\"") << "}\n";
    if (!log) throw std::runtime_error("command_log_write_failed");
    if(neutral && success && after > release_trigger + .004)
      throw std::runtime_error("neutral_publication_completed_after_release_deadline");
    if(loading_row && !surface_research::FiniteLoadingPublishWindow::completed_in_time(start,before,after))
      throw std::runtime_error("target_publish_completed_after_fixed_endpoint");
    return message;
  };

  const int original_flags = fcntl(STDIN_FILENO, F_GETFL);
  try {
    if (!log) throw std::runtime_error("command_log_open_failed");
    if (!output) throw std::runtime_error("summary_open_failed");
    if (loading_cache && !loading_trace) throw std::runtime_error("loading_trace_open_failed");
    if (original_flags < 0 || fcntl(STDIN_FILENO, F_SETFL, original_flags | O_NONBLOCK) < 0) {
      throw std::runtime_error("stdin_nonblocking_failed");
    }
    moving_unloaded_stream::Gate gate;
    const double boot = mono();
    double ready_at = 0, next_tick = 0;
    bool ready = false;
    while (!finished) {
      if(loading_cache) drain_loading();
      else executor.spin_some();
      if (interrupted || !rclcpp::ok()) {
        reason = interrupted ? "signal_" + std::to_string(interrupted) : "ros_shutdown";
        break;
      }
      // Default discovery retains three target readers; the ordinary C26 topology
      // explicitly selects four (driver, recorder, parent and independent monitor).
      // Discovery still is not delivery proof; disabled PROBE must pass separately.
      if (!ready) {
        ready = !loading_cache || (loading_subscription->get_publisher_count()==1 && loading_cache->ready(mono_ns()));
        for (auto &[id, axis] : axes) {
          (void)id;
          axis.target_readers = axis.publisher->get_subscription_count();
          if (axis.target_readers < config.required_target_readers) { ready = false; break; }
          axis.control_readers = axis.control->get_subscription_count();
          if (axis.control_readers == 0) { ready = false; break; }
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
          std::cout << "],\"required_target_readers\":" << config.required_target_readers
                    << ",\"reader_counts\":{";
          first = true;
          for (const auto &[id, axis] : axes) {
            if (!first) std::cout << ',';
            first = false;
            std::cout << json(std::to_string(id)) << ":{\"target\":" << axis.target_readers
                      << ",\"control\":" << axis.control_readers << '}';
          }
          std::cout << "}}" << std::endl;
        }
      }
      char buffer[128];
      const auto count = read(STDIN_FILENO, buffer, sizeof(buffer));
      moving_unloaded_stream::Event event;
      if (count == 0) event = gate.eof();
      else if (count > 0) event = gate.feed(std::string(buffer, static_cast<size_t>(count)), ready, mono());
      else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        throw std::runtime_error("stdin_read_failed");
      }
      if (event.kind == moving_unloaded_stream::Kind::Abort || event.kind == moving_unloaded_stream::Kind::Failure) {
        reason = event.reason;
        break;
      }
      if (event.kind == moving_unloaded_stream::Kind::Release) {
        release_trigger = event.trigger_time;
        release_received = mono();
        success = finished = true;
        reason = event.reason;
        break; // Source-specific withdrawal follows; no later trajectory publish.
      }
      if (event.kind == moving_unloaded_stream::Kind::Probe || event.kind == moving_unloaded_stream::Kind::Check) {
        std::map<int, Message> probes;
        for (const auto &[id, axis] : axes) {
          (void)axis;
          probes.emplace(id, publish(id, plan.sample(id, 0), 0, false, false, true));
        }
        // This is a publish fence, not a driver/recorder delivery confirmation.
        // No periodic target is sent until the later, separate ARM command.
        log.flush();
        if (!log) throw std::runtime_error("probe_command_log_flush_failed");
        std::cout << "{\"type\":" << json(event.kind == moving_unloaded_stream::Kind::Check ? "CHECKED" : "PROBED")
                  << ",\"client_id\":" << json(config.client)
                  << ",\"probed\":" << mono() << ",\"valid_for\":" << valid_for << ",\"axes\":{";
        bool first = true;
        for (const auto &[id, message] : probes) {
          if (!first) std::cout << ',';
          first = false;
          std::cout << json(std::to_string(id)) << ":{\"last_sequence\":" << message.sequence
                    << ",\"request_id\":" << message.request_id
                    << ",\"stamp_sec\":" << message.header.stamp.sec
                    << ",\"stamp_nanosec\":" << message.header.stamp.nanosec
                    << ",\"probe_count\":" << axes.at(id).probe_count << '}';
        }
        std::cout << "}}" << std::endl;
      }
      if (event.kind == moving_unloaded_stream::Kind::Arm) {
        if(loading_cache)loading_cache->arm(mono_ns());
        armed = true;
        arm_start = mono();
        next_tick = arm_start;
        std::cout << "{\"type\":\"ARMED\",\"armed\":" << arm_start << "}" << std::endl;
      }
      if (event.kind == moving_unloaded_stream::Kind::Start) {
        if(loading_cache)loading_cache->start(mono_ns());
        started = true;
        start = mono();
        gate.bind_start(start);
        next_tick = start;
        std::cout << "{\"type\":\"START\",\"started\":" << start << "}" << std::endl;
      }
      const double now = mono();
      const auto endpoint = gate.tick(now);
      if (endpoint.kind == moving_unloaded_stream::Kind::Failure) {
        reason = endpoint.reason;
        break;
      }
      if (endpoint.kind == moving_unloaded_stream::Kind::Release) {
        release_trigger = endpoint.trigger_time;
        release_received = now;
        success = finished = true;
        reason = endpoint.reason;
        break;  // Source NEUTRAL is next; no endpoint trajectory target.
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
          reason = "fixed_endpoint_not_dispatched";
          break;
        } else {
          for (const auto &[id, axis] : axes) {
            (void)axis;
            publish(id, plan.sample(id, elapsed), elapsed, false, !started);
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
  if (success && end > release_trigger + .004) {
    success = false;
    reason = "fixed_endpoint_dispatch_late";
  }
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
  // The source withdrawal has already been published and acknowledged. Keep
  // new trace serialization out of the finite 500 Hz source loop.
  if(loading_cache) {
    write_loading_trace(loading_trace,loading_rows);loading_trace.close();
    if(!loading_trace){success=false;reason+="; loading_trace_finalize_failed";}
  }
  if (original_flags >= 0) fcntl(STDIN_FILENO, F_SETFL, original_flags);
  log.close();
  if (!log) { success = false; reason += "; command_log_finalize_failed"; }
  double max_gap = 0, max_publish_duration = 0;
  uint64_t commands = 0, probe_count = 0;
  std::ostringstream summary;
  summary << std::setprecision(17) << "{\"success\":" << (success ? "true" : "false")
    << ",\"reason\":" << json(reason) << ",\"source\":" << json(config.client)
    << ",\"plan\":" << json(config.plan) << ",\"planned_duration\":" << plan.duration
    << ",\"release_trigger\":" << release_trigger
    << ",\"release_received\":" << release_received
    << ",\"release_protocol\":\"motion_triggered_unloaded26_v1\""
    << ",\"release_gate_sha256\":\"" << UNLOADED_GATE_SHA256 << "\""
    << ",\"armed\":" << arm_start << ",\"arming_duration\":" << (armed ? (started ? start : end) - arm_start : 0)
    << ",\"started\":" << start << ",\"ended\":" << end
    << ",\"actual_duration\":" << (started ? end - start : 0)
    << ",\"frequency_hz\":500,\"valid_for\":" << valid_for
    << ",\"required_target_readers\":" << config.required_target_readers
    << ",\"neutral_control_request_id\":" << neutral_control_request_id
    << ",\"source_sha256\":\"" << RIG_SOURCE_SHA256
    << "\",\"plan_header_sha256\":\"" << RIG_PLAN_HEADER_SHA256
    << "\",\"cmake_sha256\":\"" << RIG_CMAKE_SHA256 << "\",\"axes\":{";
  bool first = true;
  for (const auto &[id, axis] : axes) {
    if (!first) summary << ',';
    first = false;
    summary << json(std::to_string(id)) << ":{\"commands\":" << axis.probe_count + axis.arm_count + axis.plan_count + axis.neutral_count
      << ",\"probe_count\":" << axis.probe_count
      << ",\"arm_commands\":" << axis.arm_count
      << ",\"plan_commands\":" << axis.plan_count << ",\"neutral_commands\":" << axis.neutral_count
      << ",\"neutral_dds_acked\":" << (axis.neutral_dds_acked ? "true" : "false")
      << ",\"last_sequence\":" << axis.sequence << ",\"max_gap\":" << axis.max_gap
      << ",\"max_publish_duration\":" << axis.max_publish_duration << '}';
    commands += axis.probe_count + axis.arm_count + axis.plan_count + axis.neutral_count;
    probe_count += axis.probe_count;
    max_gap = std::max(max_gap, axis.max_gap);
    max_publish_duration = std::max(max_publish_duration, axis.max_publish_duration);
  }
  summary << "},\"adaptive_loading\":"<<(loading_cache?"true":"false")
    <<",\"loading_torque_probe\":"<<(config.loading_torque_probe?"true":"false")
    <<",\"loading_progress_gate_sha256\":\""<<LOADING_PROGRESS_GATE_SHA256<<"\""
    <<",\"loading_torque_probe_sha256\":\""<<LOADING_TORQUE_PROBE_SHA256<<"\""
    <<",\"loading_input_sha256\":\""<<LOADING_INPUT_SHA256<<"\""
    <<",\"loading_amplitude_sha256\":\""<<LOADING_AMPLITUDE_SHA256<<"\""
    <<",\"loading_observer_sha256\":\""<<LOADING_OBSERVER_SHA256<<"\""
    <<",\"loading_publish_window_sha256\":\""<<LOADING_WINDOW_SHA256<<"\""
    <<",\"loading_trace\":"<<json(config.loading_trace)<<",\"loading_rows\":"<<loading_rows.size()
    <<",\"loading_completions\":"<<loading_completions
    <<",\"loading_warmup_gaps\":"<<(loading_cache?loading_cache->warmup_gaps():0)
    <<",\"maximum_receive_work_ns\":"<<maximum_receive_work_ns
    <<",\"loading_late_ticks_held\":"<<loading_late_ticks_held;
  summary << ",\"commands\":" << commands << ",\"probe_count\":" << probe_count << ",\"max_gap\":" << max_gap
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
    std::cout << "{\"source\":\"plan_stream.cpp\",\"source_sha256\":\"" << RIG_SOURCE_SHA256
      << "\",\"plan_header_sha256\":\"" << RIG_PLAN_HEADER_SHA256
      << "\",\"cmake_sha256\":\"" << RIG_CMAKE_SHA256
      << "\",\"loading_input_sha256\":\"" << LOADING_INPUT_SHA256
      << "\",\"loading_amplitude_sha256\":\"" << LOADING_AMPLITUDE_SHA256
      << "\",\"loading_observer_sha256\":\"" << LOADING_OBSERVER_SHA256
      << "\",\"loading_publish_window_sha256\":\"" << LOADING_WINDOW_SHA256
      << "\",\"loading_progress_gate_sha256\":\"" << LOADING_PROGRESS_GATE_SHA256
      << "\",\"loading_torque_probe_sha256\":\"" << LOADING_TORQUE_PROBE_SHA256
      << "\",\"compiler_id\":\"" << RIG_COMPILER_ID
      << "\",\"compiler_version\":\"" << RIG_COMPILER_VERSION
      << "\",\"build_type\":\"" << RIG_BUILD_TYPE << "\"}\n";
    return 0;
  }
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::cout << "Usage: rig_plan_stream --plan plan.csv --client ID --commands commands.jsonl "
      "--summary summary.json [--ready-timeout 10] [--arm-timeout 10] [--go-timeout 30] "
      "[--required-target-readers 3|4]\n"
      "Optional finite native-P amplitude source requires all: --loading-epoch INTEGER "
      "--loading-a-source ID --loading-a-token TOKEN --loading-c-token TOKEN --loading-trace NEW.jsonl.\n"
      "This preserves native C P164/D327/V2047 and the base position waveform; only FF amplitude adapts.\n"
      "Optional --loading-torque-probe 1 requires those bindings and selects a separate finite diagnostic.\n"
      "It preserves P164 until recent A/C position progress permits a snapshot-seeded P0 pulse; D327/V2047 stay fixed.\n"
      "The 250ms pulse peaks at0.38Nm then requests native velocity-bias compensation through the original endpoint.\n"
      "This diagnostic does not qualify continuous motion or moving release; its changed P envelope needs an explicit supervisor binding.\n"
      "It requires a contiguous 250ms TxCompletion warmup and fresh matched A/C snapshots at GO.\n"
      "Source loss, gaps after ARM, invalid snapshots or age over20ms fail and withdraw this C source.\n"
      "CSV: time,axis,position,velocity,kp,kd,torque; axes 1/2/3, radians/rad/s/Nm.\n"
      "Each axis starts at 0, times strictly increase, final times agree. Last rows define "
      "duration; their target values are never sent. Intermediate rows use zero-order hold.\n"
      "Each initial target must have velocity=torque=0. After READY send ARM\\n to repeat that target.\n"
      "Optional PROBE\\n before ARM publishes each axis's initial target once and emits a PROBED sequence/stamp fence.\n"
      "Optional CHECK\\n after PROBE and before ARM publishes one fresh initial target and emits CHECKED, with probe_count=2.\n"
      "CHECK is one-shot, does not arm, cannot be retried or batched with PROBE, and does not reset deadlines.\n"
      "PROBE does not arm or repeat targets, cannot be retried, and does not reset handshake deadlines.\n"
      "PROBED is not driver delivery proof. Disabled-state checks, exact rejection/recording and expiry drain belong to the supervisor.\n"
      "READY/ARMED are producer states, not proof of driver delivery. The supervisor must verify actual applied wire output.\n"
      "READY requires at least --required-target-readers target subscribers per axis (default 4), plus one control subscriber.\n"
      "READY reader_counts records the graph counts used by that check; counts do not identify readers or prove delivery.\n"
      "After that verification, GO\\n starts elapsed=0 with continuous sequence numbers. No GO means no trajectory advance.\n"
      "At GO+26 the stream automatically withdraws; dispatch later than4ms fails.\n"
      "External RELEASE is invalid. ABORT\\n, EOF, partial input at endpoint or handshake timeout fails and neutralizes.\n"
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
    if (plan.duration != 26. || plan.axes.size() != 1 || plan.axes.begin()->first != 3)
      throw std::runtime_error("Fixed26 release requires a C-only26s plan");
    if(config.adaptive())for(const auto& knot:plan.axes.at(3)) {
      (void)native_frame(knot.target);
      if(std::abs(knot.target.torque)>LoadingAmplitude::initial+1e-12)
        throw std::runtime_error("loading_base_amplitude_bound");
    }
    return run(config, plan);
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
