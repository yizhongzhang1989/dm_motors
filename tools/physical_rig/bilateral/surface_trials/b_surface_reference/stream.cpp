#include "command_journal.hpp"
#include "plan_build_info.hpp"
#include "plan.hpp"
#include "b_contract.hpp"
#include "governor.hpp"
#include "b_raw_feedback.hpp"
#include <dm_motor_interfaces/msg/motor_state.hpp>
#include <can_bus/msg/frame.hpp>
#include <can_bus/msg/status.hpp>
#include <array>
#include <regex>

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
struct Options {
  std::string plan, client, commands, summary, topic_prefix, guard_token;
  uint64_t guard_epoch{};
  bool private_root=false,physical_root=false;
  double entry_native{},entry_absolute{};
  double ready_timeout{10}, arm_timeout{10}, go_timeout{1};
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
    else if (key == "--topic-prefix") out.topic_prefix=value;
    else if (key == "--private-root") {if(value!="1")throw std::runtime_error("Explicit private root flag required");out.private_root=true;}
    else if (key == "--physical-root") {if(value!="1")throw std::runtime_error("Explicit physical root flag required");out.physical_root=true;}
    else if (key == "--guard-token") out.guard_token=value;
    else if (key == "--guard-epoch") {
      if(value.empty()||value.find_first_not_of("0123456789")!=std::string::npos)throw std::runtime_error("Unsigned epoch required");
      out.guard_epoch=std::stoull(value);
    }
    else if (key == "--entry-native") out.entry_native=rig_plan::number(value);
    else if (key == "--entry-absolute") out.entry_absolute=rig_plan::number(value);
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
  const std::string domain=std::getenv("ROS_DOMAIN_ID")?std::getenv("ROS_DOMAIN_ID"):"";
  const bool private_scope=domain=="209"&&!out.physical_root&&
    (std::regex_match(out.topic_prefix,std::regex("/dwell_relative_private418_691_[0-9]+_[0-9]+"))||
      (out.private_root&&out.topic_prefix.empty()));
  const bool physical_scope=domain=="0"&&out.physical_root&&!out.private_root&&out.topic_prefix.empty();
  if(!(private_scope||physical_scope)||!out.guard_epoch||out.guard_token.empty()||
     !values.count("--entry-native")||!values.count("--entry-absolute"))
    throw std::runtime_error("B governor requires explicit209private or0physical root and exact entry/epoch/token");
  if(out.ready_timeout>10||out.arm_timeout>10||out.go_timeout>1)
    throw std::runtime_error("B fixed preparation deadline exceeded");
  b_positioning::entry(out.entry_absolute,out.entry_native);
  return out;
}
struct Axis {
  rclcpp::Publisher<Message>::SharedPtr publisher;
  rclcpp::Publisher<Request>::SharedPtr control;
  uint64_t sequence{}, arm_count{}, plan_count{}, neutral_count{};
  bool neutral_dds_acked{false};
  double last{}, max_gap{}, max_publish_duration{};
};

int run(const Options &config, const rig_plan::Plan &plan) {
  // ROS signal shutdown would invalidate publishers before neutralization.
  // The supervisor still owns explicit STOP and independent wire confirmation.
  rclcpp::init(0, nullptr, rclcpp::InitOptions{}, rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  std::signal(SIGPIPE, SIG_IGN);
  auto node = std::make_shared<rclcpp::Node>("b_governed_positioning_stream");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  b_positioning::plan(plan);
  std::map<int, Axis> axes;
  for (const auto &[axis, knots] : plan.axes) {
    (void)knots;
    auto publisher = node->create_publisher<Message>(config.topic_prefix+"/motor_" + std::to_string(axis) + "/target",
      rclcpp::QoS(1).reliable());
    auto control = node->create_publisher<Request>(config.topic_prefix+"/motor_" + std::to_string(axis) + "/control",
      rclcpp::QoS(1).reliable());
    axes.emplace(axis, Axis{publisher, control});
  }


  using State=dm_motor_interfaces::msg::MotorState;
  using Frame=can_bus::msg::Frame;
  using Status=can_bus::msg::Status;
  std::array<State::ConstSharedPtr,3> state;
  std::array<double,3> state_at{};
  std::vector<rclcpp::Subscription<State>::SharedPtr> state_sub;
  for(int a=1;a<=3;++a)state_sub.push_back(node->create_subscription<State>(config.topic_prefix+"/motor_"+std::to_string(a)+"/state",rclcpp::QoS(1).best_effort(),[&,a](State::ConstSharedPtr v){state[a-1]=v;state_at[a-1]=mono();}));
  Status::ConstSharedPtr bus;double bus_at=0;
  auto bus_sub=node->create_subscription<Status>((config.topic_prefix.empty()?"/can/main":config.topic_prefix+"/can")+"/status",rclcpp::QoS(1).best_effort(),[&](Status::ConstSharedPtr v){bus=v;bus_at=mono();});
  std::optional<surface_research::StaticRawFeedback> feedback;
  std::string raw_fault;
  auto accept=[&](Frame::ConstSharedPtr frame) {
    try {
      auto v=surface_research::static_raw_feedback(*frame);
      if(!v)return;
      if(feedback&&v->received_ns<=feedback->received_ns)throw std::runtime_error("B raw time regression");
      feedback=*v;
    }catch(const std::exception& e){raw_fault=e.what();}
  };
  auto raw_sub=node->create_subscription<Frame>((config.topic_prefix.empty()?std::string("/can/main"):config.topic_prefix+"/can")+"/clients/"+config.guard_token+"/rx",rclcpp::QoS(8).best_effort(),accept);
  auto guard=[&](bool active) {
    Frame frame;rclcpp::MessageInfo info;
    for(unsigned n=0;n<8;++n){if(!raw_sub->take(frame,info))break;accept(std::make_shared<Frame>(frame));}
    const double now=mono();
    if(!raw_fault.empty())throw std::runtime_error(raw_fault);
    if(!feedback||!bus||now-bus_at>=.1||now<bus_at||!bus->ready||!bus->endpoint_ready||bus->epoch!=config.guard_epoch||
       bus->backend!=(config.physical_root?"serial":"virtual")||
       (config.physical_root&&bus->port!="/dev/serial/by-id/usb-HDSC_CDC_Device_00000000050C-if00")||!bus->group_faults.empty()||std::any_of(bus->client_faults.begin(),bus->client_faults.end(),[](bool v){return v;}))
      throw std::runtime_error("B private bus unavailable/faulted/changed");
    auto it=std::find(bus->client_names.begin(),bus->client_names.end(),config.topic_prefix+"/motor_2/motor_controller");
    const auto ix=std::distance(bus->client_names.begin(),it);
    if(it==bus->client_names.end()||size_t(ix)>=bus->client_tokens.size()||bus->client_tokens[ix]!=config.guard_token)
      throw std::runtime_error("B route token mismatch");
    for(unsigned a=0;a<3;++a) {
      const auto& st=state[a];
      if(!st||now<state_at[a]||now-state_at[a]>=.1||st->simulated==config.physical_root||st->motor_id!=a+1||st->master_id!=0||
         !st->ready||!st->absolute_position_valid||st->host_fault||st->device_fault||st->mode!=1||
         st->direction!=1||st->pmax!=12.5||st->vmax!=50||st->tmax!=10||
         std::max(st->mos_temperature,st->rotor_temperature)>=50)
        throw std::runtime_error("B positioning state identity/freshness boundary");
      if(a!=1&&(st->status!=0||st->target_active||!st->active_source.empty()))
        throw std::runtime_error("A/C must remain disabled without a target");
      if(a==1&&(!st->control_owner.empty()||st->task_active||(!st->active_source.empty()&&st->active_source!=config.client)))
        throw std::runtime_error("B unexpected control source");
    }
    if(std::max(feedback->mos_temperature,feedback->rotor_temperature)>=50)
      throw std::runtime_error("B raw temperature boundary");
    b_positioning::physical(config.entry_absolute+b_positioning::delta(feedback->native_position,config.entry_native),feedback->velocity);
    return b_positioning::sample(now,feedback->receive_time,feedback->native_position,feedback->velocity,
       feedback->torque,feedback->status,config.entry_native,active);
  };

  b_journal::Store<> journal;
  std::ofstream log(config.commands);
  std::ofstream output(config.summary);
  log << std::setprecision(17);
  std::cout << std::setprecision(17);
  bool armed = false, started = false, finished = false, success = false;
  double arm_start = 0, start = 0, end = 0;
  std::string reason;
  b_positioning::Governor governor;
  uint64_t decision_feedback_ns=0;double decision_velocity=0.,decision_feedback_age=0.;
  std::vector<std::string> neutral_errors;

  const auto publish = [&](int id, const rig_plan::Target &target, double sample_elapsed,
      bool neutral, bool preparing = false) {
    if(id!=2)throw std::runtime_error("Unexpected source axis");
    if(!neutral){b_positioning::target(target);guard(true);}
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
    if(!neutral&&started&&before>=start+plan.duration)throw std::runtime_error("B target crossed finite endpoint");
    if(!neutral&&started) {
      decision_feedback_age=before-double(decision_feedback_ns)*1e-9;
      if(!decision_feedback_ns||decision_feedback_age<0||decision_feedback_age>=b_positioning::freshness)
        throw std::runtime_error("B governor decision feedback stale at publication");
    }
    if (!neutral) journal.require_target_room();
    if (neutral) axis.control->publish(withdrawal);
    else axis.publisher->publish(message);
    const double after = mono();
    if (axis.last > 0) axis.max_gap = std::max(axis.max_gap, before - axis.last);
    axis.last = before;
    axis.max_publish_duration = std::max(axis.max_publish_duration, after - before);
    if (neutral) ++axis.neutral_count;
    else if (preparing) ++axis.arm_count;
    else ++axis.plan_count;
    b_journal::Record record;
    record.axis=id;record.sequence=message.sequence;
    record.request_id=neutral?withdrawal.request_id:message.request_id;
    record.operation=neutral?int(Request::NEUTRAL):0;
    record.elapsed=started?before-start:0;record.arm_elapsed=armed?before-arm_start:0;
    record.sample_elapsed=sample_elapsed;record.before=before;record.after=after;
    record.stamp_sec=message.header.stamp.sec;record.stamp_nanosec=message.header.stamp.nanosec;
    record.target=target;record.governor_ticks=governor.ticks;
    record.accumulator=governor.accumulator;record.force_code=governor.force_code;
    record.feedback_ns=decision_feedback_ns;record.velocity=decision_velocity;record.age=decision_feedback_age;
    record.surface_phase=governor.phase;record.decision_position=feedback?feedback->native_position:config.entry_native;record.neutral=neutral;record.preparing=preparing;journal.append(record);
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
    bool ready = false;
    while (!finished) {
      executor.spin_some();
      if (interrupted || !rclcpp::ok()) {
        reason = interrupted ? "signal_" + std::to_string(interrupted) : "ros_shutdown";
        break;
      }
      if (!ready) {
        ready = std::all_of(axes.begin(), axes.end(), [](const auto &entry) {
          return entry.second.publisher->get_subscription_count() >= 3 &&
                 entry.second.control->get_subscription_count() > 0;
        });
        ready = ready && feedback && bus && std::all_of(state.begin(),state.end(),[](const auto& s){return bool(s);});
        if(!raw_fault.empty())throw std::runtime_error(raw_fault);
        if (ready) {
          guard(false);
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
        armed = true;
        arm_start = mono();
        next_tick = arm_start;
        std::cout << "{\"type\":\"ARMED\",\"armed\":" << arm_start << "}" << std::endl;
      }
      if (event.kind == rig_plan::InputKind::Start) {
        started = true;
        start = mono();
        next_tick = start;
        std::cout << "{\"type\":\"START\",\"started\":" << start << "}" << std::endl;
      }
      const double now = mono();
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
        if(started)guard(true);
        const bool reached=started&&governor.complete();
        if (started && (elapsed >= plan.duration || reached)) {
          success = reached;
          finished = true;
          reason = reached?"surface_reference_complete":"finite_duration";
        } else {
          for (const auto &[id, axis] : axes) {
            (void)axis;
            auto target=b_positioning::initial();
            if(started) {
              guard(true);
              decision_feedback_ns=feedback->received_ns;
              decision_velocity=feedback->velocity;
              decision_feedback_age=mono()-feedback->receive_time;
              target=governor.tick(elapsed,config.entry_absolute+b_positioning::delta(feedback->native_position,config.entry_native),decision_velocity);
            }
            publish(id, target, elapsed, false, !started);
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
  // The supervisors observe source NEUTRAL and begin STOP independently.
  // Command formatting and disk writes happen only after withdrawal/ack.
  try {
    const auto quoted_source=json(config.client);
    for(size_t i=0;i<journal.size();++i)b_journal::serialize(log,journal.at(i),quoted_source);
  } catch(const std::exception& error) {
    success=false;reason+="; journal_serialize_failed:"+std::string(error.what());
  }
  log.close();
  if (!log) { success = false; reason += "; command_log_finalize_failed"; }
  double max_gap = 0, max_publish_duration = 0;
  uint64_t commands = 0;
  std::ostringstream summary;
  summary << std::setprecision(17) << "{\"success\":" << (success ? "true" : "false")
    << ",\"reason\":" << json(reason) << ",\"source\":" << json(config.client)
    << ",\"surface_phase\":" << governor.phase << ",\"load_started_elapsed\":" << governor.load_started << ",\"withdraw_started_elapsed\":" << governor.withdraw_started
    << ",\"plan\":" << json(config.plan) << ",\"planned_duration\":" << plan.duration
    << ",\"armed\":" << arm_start << ",\"arming_duration\":" << (armed ? (started ? start : end) - arm_start : 0)
    << ",\"started\":" << start << ",\"ended\":" << end
    << ",\"actual_duration\":" << (started ? end - start : 0)
    << ",\"frequency_hz\":500,\"valid_for\":" << valid_for
    << ",\"neutral_control_request_id\":" << neutral_control_request_id
    << ",\"source_sha256\":\"" << RIG_SOURCE_SHA256
    << "\",\"journal_sha256\":\"" << RIG_JOURNAL_SHA256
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
    std::cout << "{\"source_sha256\":\"" << RIG_SOURCE_SHA256 << "\",\"contract_sha256\":\"" << RIG_CONTRACT_SHA256
      << "\",\"governor_sha256\":\"" << RIG_GOVERNOR_SHA256 << "\",\"raw_sha256\":\"" << RIG_RAW_SHA256
      << "\",\"journal_sha256\":\"" << RIG_JOURNAL_SHA256
      << "\",\"plan_header_sha256\":\"" << RIG_PLAN_HEADER_SHA256 << "\",\"cmake_sha256\":\"" << RIG_CMAKE_SHA256 << "\"}\n";return 0;
  }
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::cout << "B-only P0/D819 slow speed governor. Requires --plan two-row30s descriptor, --client, --commands, --summary, --guard-token, --guard-epoch, --entry-native, --entry-absolute.\n"
      "Private209: --private-root 1 --topic-prefix empty, or private691namespace. Physical0: explicit --physical-root 1 and root namespace; exact serial/epoch/token/state guards.\n"
      "Independent reviewed owner/monitor must enable, supervise and prove STOP. Source sends only Btargets and source-scoped NEUTRAL. No user-facing stiffness control.\n"
      "READY -> ARM -> ARMED -> GO. ABORT/EOF/timeouts withdraw. Max30s, trip0.13rad, total0.32rad. Every emitted tick advances the frozen governor once, no catch-up bursts.\n";return 0;
  }
  try {
    const auto config = options(argc, argv);
    std::ifstream input(config.plan);
    if (!input) throw std::runtime_error("Cannot open plan");
    const auto plan = rig_plan::parse(input);
    b_positioning::plan(plan);
    return run(config, plan);
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
