// Fixed B-only scout physics sensitivity; no ROS, device action or edge classifier.
#include <dm_motor_control/simulation/model.hpp>
#include "plan.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

using dm_motor::simulation::DeviceParameters;
using dm_motor::simulation::VirtualMotor;
using Tick = int64_t;
#ifndef PHYSICS_HZ
#define PHYSICS_HZ 32000
#endif
static_assert(PHYSICS_HZ == 32000 || PHYSICS_HZ == 64000, "Selected integration rates only");
constexpr double dt = 1. / PHYSICS_HZ;
constexpr Tick period = PHYSICS_HZ / 500, latency = PHYSICS_HZ / 1000,
  trace_period = PHYSICS_HZ / 200, arm_ticks = PHYSICS_HZ / 2,
  tail_ticks = PHYSICS_HZ / 2;
constexpr double speed_limit = .5, torque_limit = .8, extent_limit = 6.4;

std::string bytes(const dm_motor::Frame & frame)
{
  std::ostringstream s;
  s << std::hex << std::setfill('0');
  for (auto value : frame.data) {s << std::setw(2) << unsigned(value);}
  return s.str();
}
struct PendingCommand {Tick sent, due; std::string kind; dm_motor::Frame frame;};
struct PendingFeedback {Tick sample, due; std::string kind; dm_motor::Frame frame;};

int main(int argc, char ** argv)
{
  try {
    if (argc != 6) {throw std::invalid_argument("Require MODELS PLAN TRACE delay_ms hold|neutral");}
    const std::string delay_arg=argv[4], mode=argv[5];
    if (!((delay_arg=="2" || delay_arg=="20") && (mode=="hold" || mode=="neutral")) &&
      !(delay_arg=="100" && mode=="neutral")) {
      throw std::invalid_argument("Unselected finite-stop timing;100ms neutral is legacy regression only");
    }
    const Tick stop_delay=std::stoi(delay_arg)*(PHYSICS_HZ/1000);
    const bool neutral_before_disable=mode=="neutral";
    const auto models = YAML::LoadFile(argv[1]);
    std::ifstream input(argv[2]);
    if (!input) {throw std::runtime_error("Cannot open exact producer plan");}
    const auto plan = rig_plan::parse(input);
    if (plan.axes.size() != 1 || plan.axes.begin()->first != 2 ||
      (plan.duration != 6. && plan.duration != 60.))
    {throw std::invalid_argument("Fixed scout requires B only and exactly 6 or 60 s");}
    const auto axis = static_cast<size_t>(plan.axes.begin()->first - 1);
    const auto & knots = plan.axes.begin()->second;
    const Tick plan_ticks = static_cast<Tick>(std::llround(plan.duration / dt));
    if (plan_ticks % period != 0 || std::abs(plan_ticks * dt - plan.duration) > 1e-12 ||
      knots.size() != 4 || knots[0].time != 0 || knots[1].time != .002 ||
      knots[2].time != .5 || knots[3].time != plan.duration)
    {throw std::invalid_argument("Exact four-knot scout CSV required: 0,.002,.5,duration, held at 500 Hz");}

    std::array<DeviceParameters, 3> pars;
    for (size_t i = 0; i < pars.size(); ++i) {
      pars[i] = dm_motor::simulation::device_parameters(
        dm_motor::simulation::motor_model_values(models, "motor_" + std::to_string(i + 1)));
      auto & p = pars[i];
      p.motor.id = i + 1; p.motor.master = 0; p.motor.mode = dm_motor::Mode::Mit;
      p.integration_step = dt;
      if (!p.persistence_file.empty() || p.command_delay != .001 || p.feedback_delay != .001 ||
        p.physics.gravity_torque != 0 || p.physics.joint_stiffness != 0 || p.physics.load_torque != 0 ||
        p.physics.initial_position != 0 || p.physics.initial_velocity != 0 ||
        p.encoder_resolution != 0 || p.encoder_noise_stddev != 0 || p.encoder_sample_period != 0 ||
        p.motor.mapping.p != 12.5 || p.motor.mapping.v != 50. || p.motor.mapping.t != 10.)
      {throw std::invalid_argument("Scout requires local zero initial state, original exact map/encoder and 1 ms transport, no other load/persistence");}
      if (i != axis && (p.physics.lower_limit >= -12 || p.physics.upper_limit <= 12))
      {throw std::invalid_argument("Inactive A/C must remain free of contact");}
    }
    const auto & b = pars[axis].physics;
    const bool free_case = b.lower_limit < -12 && b.upper_limit > 12;
    const bool rigid_case = b.lower_limit < -12 && b.upper_limit == .05 &&
      b.contact_stiffness == 20000. && b.contact_damping == 2.;
    const bool soft_case = b.lower_limit == -.05 && b.upper_limit > 12 &&
      b.contact_stiffness == 200. && b.contact_damping == 2.;
    if (!free_case && !rigid_case && !soft_case)
    {throw std::invalid_argument("Only fixed free, upper rigid .05 or lower soft -.05 sensitivity cases are permitted");}
    if (plan.duration == 60. && !free_case)
    {throw std::invalid_argument("Long boundary cases are free-space only");}
    const double ff_step = 20. / 4095.;
    const double rest_request = (2050. + .5) * 20. / 4095. - 10.;
    const double plus_request = (2050. + 37. + .5) * 20. / 4095. - 10.;
    const double minus_request = (2050. - 37. + .5) * 20. / 4095. - 10.;
    const int direction = knots[2].target.torque == plus_request ? 1 :
      knots[2].target.torque == minus_request ? -1 : 0;
    if (!direction || (rigid_case && direction != 1) || (soft_case && direction != -1) ||
      (plan.duration == 60. && direction != 1))
    {throw std::invalid_argument("Fixed net37 drive or selected face/direction differs");}
    for (size_t i = 0; i < knots.size(); ++i) {
      const auto & row = knots[i];
      const double expected = i == 1 ? rest_request : i == 2 ?
        (direction == 1 ? plus_request : minus_request) : 0.;
      if (row.target.position != 0 || row.target.kp != 0 || row.target.velocity != 0 ||
        row.target.kd != 1. || row.target.torque != expected)
      {throw std::invalid_argument("Exact selected P0/D1/zero-v/net37 four-knot request required");}
      const auto encoded = dm_motor::mit_frame(axis + 1,
        {row.target.position, row.target.velocity, row.target.kp, row.target.kd, row.target.torque},
        pars[axis].motor.mapping);
      const auto actual = dm_motor::decode_mit(encoded, pars[axis].motor.mapping);
      const unsigned torque_code = ((encoded.data[6] & 15u) << 8) | encoded.data[7];
      const unsigned velocity_code = (unsigned(encoded.data[2]) << 4) | (encoded.data[3] >> 4);
      const unsigned expected_code = i == 1 ? 2050u : i == 2 ? unsigned(2050 + direction * 37) : 2047u;
      const double expected_net = i == 1 ? 0. : i == 2 ? direction * 37 * ff_step :
        -3 * ff_step;
      if (torque_code != expected_code || velocity_code != 2047u || actual.kp != 0 ||
        actual.kd != 1. || std::abs(actual.kd * actual.v + actual.t - expected_net) > 1e-12)
      {throw std::runtime_error("Actual production tuple differs from the selected quantized net input");}
    }
    if (knots.back().target.torque != 0)
    {throw std::invalid_argument("Final duration sentinel must declare zero requested feedforward");}

    std::array<VirtualMotor, 3> motors{{VirtualMotor(pars[0]), VirtualMotor(pars[1]), VirtualMotor(pars[2])}};
    const float bandwidth = 100.f;
    uint32_t bandwidth_raw;
    std::memcpy(&bandwidth_raw, &bandwidth, sizeof(bandwidth_raw));
    for (size_t i = 0; i < motors.size(); ++i) {
      if (motors[i].status() != 0 || motors[i].commands() != 0 ||
        (i == axis && motors[i].register_value(32) != bandwidth_raw))
      {throw std::runtime_error("Disabled devices/selected B V_BW100 initialization failed");}
    }
    std::ofstream trace(argv[3]), events(std::string(argv[3]) + ".events.csv"),
      rx(std::string(argv[3]) + ".rx.csv");
    if (!trace || !events || !rx) {throw std::runtime_error("Cannot create probe outputs");}
    trace << std::setprecision(17); events << std::setprecision(17); rx << std::setprecision(17);
    trace << "time,plan_elapsed,axis,in_postplan_tail,command_kind,command_p,command_v,command_kp,command_kd,command_t,command_hex"
      ",feedback_valid,feedback_sample_time,feedback_delivery_time,feedback_age,q_reported,v_reported,t_reported,reported_status"
      ",native_estimate_reported,native_estimate_over_mapping,peak_abs_speed,peak_abs_displacement"
      ",contact_torque_B,contact_penetration_B,reported_extent,observed_guard_violation";
    for (size_t i = 1; i <= 3; ++i) {
      trace << ",q_truth" << i << ",v_truth" << i << ",t_truth" << i
        << ",status" << i << ",mit_commands" << i;
    }
    trace << '\n';
    events << "kind,send_time,application_time,feedback_delivery_time,command_hex,feedback_hex\n";
    rx << "kind,sample_time,delivery_time,status,q,v,t,feedback_hex\n";
    std::deque<PendingCommand> commands;
    std::deque<PendingFeedback> feedbacks;
    // Both model ENABLE and the first ARM target enter the 1 ms queue at zero.
    const auto enable = dm_motor::special_frame(dm_motor::control_id(axis + 1, dm_motor::Mode::Mit), 0xfc);
    commands.push_back({0, latency, "enable", enable});
    dm_motor::Command applied{};
    dm_motor::Feedback reported{};
    dm_motor::Frame applied_frame{};
    std::string applied_kind = "initial";
    Tick sampled = -1, received = -1;
    bool feedback_valid = false, disabled = false;
    const double origin = motors[axis].state().position;
    double peak_speed = 0, peak_displacement = 0, peak_torque = 0;
    double reported_origin = 0, peak_reported_speed = 0, peak_reported_displacement = 0, peak_reported_torque = 0;
    double observed_low = 0, observed_high = 0, peak_native_estimate = 0;
    double first_contact_time = -1, peak_contact_torque = 0, peak_penetration = 0;
    bool drive_seen=false, transit_reached=false; double drive_origin=0.;
    bool guard_violation = false;
    std::string guard_reason = "none";
    double first_guard_time = -1;
    uint64_t expected_mit_count = 0;
    const Tick planned_end = arm_ticks + plan_ticks;
    Tick end = planned_end, disable_sent = end + stop_delay;
    Tick finish = disable_sent + latency + tail_ticks;
    auto latch_guard = [&](const std::string & reason, Tick k) {
      if (guard_violation) {return;}
      guard_violation = true; guard_reason = reason; first_guard_time = k * dt;
      // An already requested stop/tail is not restarted by a later violation.
      if (k < end) {
        end = k; disable_sent = end + stop_delay;
        finish = disable_sent + latency + tail_ticks;
      }
    };
    for (Tick k = 0; k <= finish; ++k) {
      const double now = k * dt;
      while (!commands.empty() && commands.front().due == k) {
        const auto cmd = commands.front(); commands.pop_front();
        const auto replies = motors[axis].receive(cmd.frame, now);
        if (replies.size() != 1) {throw std::runtime_error("Missing production device response");}
        if (cmd.kind == "enable") {
          if (motors[axis].status() != 1) {throw std::runtime_error("Selected model axis failed to enable");}
        } else if (cmd.kind == "arm" || cmd.kind == "mit" || cmd.kind == "neutral") {
          if (disabled) {throw std::logic_error("MIT target after disable");}
          applied = dm_motor::decode_mit(cmd.frame, pars[axis].motor.mapping);
          applied_frame = cmd.frame; applied_kind = cmd.kind;
        } else if (cmd.kind == "disable") {
          disabled = true; applied = {}; applied_frame = cmd.frame; applied_kind = "disable";
          if (motors[axis].status() != 0) {throw std::runtime_error("Model DISABLE did not take effect");}
        }
        feedbacks.push_back({k, k + latency, cmd.kind, replies.front()});
        events << cmd.kind << ',' << cmd.sent * dt << ',' << now << ',' << (k + latency) * dt
          << ',' << bytes(cmd.frame) << ',' << bytes(replies.front()) << '\n';
      }
      while (!feedbacks.empty() && feedbacks.front().due == k) {
        const auto f = feedbacks.front(); feedbacks.pop_front();
        const auto decoded = dm_motor::decode_feedback(f.frame, axis + 1, 0, pars[axis].motor.mapping);
        if (!decoded || decoded->status > 1) {throw std::runtime_error("Invalid/faulted production feedback");}
        if (!feedback_valid) {reported_origin = decoded->p;}
        reported = *decoded; sampled = f.sample; received = k; feedback_valid = true;
        peak_reported_speed = std::max(peak_reported_speed, std::abs(reported.v));
        peak_reported_displacement = std::max(peak_reported_displacement, std::abs(reported.p - reported_origin));
        peak_reported_torque = std::max(peak_reported_torque, std::abs(reported.t));
        const double observed_position = reported.p - reported_origin;
        observed_low = std::min(observed_low, observed_position);
        observed_high = std::max(observed_high, observed_position);
        const double estimate = disabled ? 0. : applied.kd * (applied.v - reported.v) + applied.t;
        peak_native_estimate = std::max(peak_native_estimate, std::abs(estimate));
        if (!std::isfinite(reported.p) || !std::isfinite(reported.v) ||
          !std::isfinite(reported.t) || !std::isfinite(estimate))
        {latch_guard("nonfinite_reported_or_native_estimate", k);}
        else if (std::abs(reported.v) > speed_limit) {latch_guard("reported_speed", k);}
        else if (std::abs(reported.t) > torque_limit) {latch_guard("reported_torque", k);}
        else if (std::abs(estimate) > torque_limit) {latch_guard("native_estimate", k);}
        else if (observed_high - observed_low > extent_limit) {latch_guard("reported_extent", k);}
        if (std::abs(observed_position) > .20) {latch_guard("reported_travel", k);}
        if (!guard_violation && k < end && f.kind=="mit" &&
          f.sample >= arm_ticks + PHYSICS_HZ/2 + latency) {
          if (!drive_seen) {drive_seen=true; drive_origin=reported.p;}
          if (direction*(reported.p-drive_origin)>=.025) {
            transit_reached=true; end=k; disable_sent=end+stop_delay;
            finish=disable_sent+latency+tail_ticks;
          }
        }
        rx << f.kind << ',' << sampled * dt << ',' << now << ',' << unsigned(reported.status)
          << ',' << reported.p << ',' << reported.v << ',' << reported.t << ',' << bytes(f.frame) << '\n';
      }
      if (feedback_valid && (k - sampled) * dt >= .1) {latch_guard("feedback_age", k);}
      if (k < end && k % period == 0) {
        // The real producer holds these exact sparse knots. Integer slot /500
        // gives the same decimal boundary as 0,.002,.5 without accumulated time.
        const double elapsed = k < arm_ticks ? 0. : double((k - arm_ticks) / period) / 500.;
        const auto target = plan.sample(axis + 1, elapsed);
        const auto frame = dm_motor::mit_frame(axis + 1,
          {target.position, target.velocity, target.kp, target.kd, target.torque}, pars[axis].motor.mapping);
        commands.push_back({k, k + latency, k < arm_ticks ? "arm" : "mit", frame});
        ++expected_mit_count;
      } else if (k == end && neutral_before_disable) {
        // Producer completion sends an encoded all-zero MIT request; its
        // decoded FF bias is deliberately retained during the stop delay.
        commands.push_back({k, k + latency, "neutral",
          dm_motor::mit_frame(axis + 1, {}, pars[axis].motor.mapping)});
        ++expected_mit_count;
      } else if (k == disable_sent) {
        commands.push_back({k, k + latency, "disable",
          dm_motor::special_frame(dm_motor::control_id(axis + 1, dm_motor::Mode::Mit), 0xfd)});
      } else if (k > end && k % period == 0 && k + 2 * latency <= finish) {
        // Tail observations only: production read query, never another MIT target.
        commands.push_back({k, k + latency, "query", dm_motor::query_frame(axis + 1)});
      }
      for (size_t i = 0; i < motors.size(); ++i) {
        const auto & s = motors[i].state();
        if (!std::isfinite(s.position) || !std::isfinite(s.velocity) || !std::isfinite(s.motor_torque) ||
          !std::isfinite(s.contact_torque) || !std::isfinite(s.total_storage) ||
          std::abs(s.position) > 12 || std::abs(s.velocity) > 26 || (i != axis && s.contact_torque != 0) ||
          motors[i].anchor().active || motors[i].transient_torque() != 0 || motors[i].status() > 1)
        {throw std::runtime_error("Finite B-scout model integrity guard at t=" + std::to_string(now) +
          " axis=" + std::to_string(i + 1) + " q=" + std::to_string(s.position) + " v=" + std::to_string(s.velocity));}
        if (i != axis && (motors[i].status() != 0 || motors[i].commands() != 0))
        {throw std::runtime_error("Unselected axis must remain disabled without commands");}
      }
      const auto & state = motors[axis].state();
      peak_speed = std::max(peak_speed, std::abs(state.velocity));
      peak_displacement = std::max(peak_displacement, std::abs(state.position - origin));
      peak_torque = std::max(peak_torque, std::abs(state.motor_torque));
      const double penetration = std::max({0., b.lower_limit - state.position, state.position - b.upper_limit});
      if (penetration > 0 && first_contact_time < 0) {first_contact_time = now;}
      peak_contact_torque = std::max(peak_contact_torque, std::abs(state.contact_torque));
      peak_penetration = std::max(peak_penetration, penetration);
      if (k % trace_period == 0) {
        const double estimate = feedback_valid && !disabled ?
          applied.kd * (applied.v - reported.v) + applied.t : 0;
        trace << now << ',' << (k - arm_ticks) * dt << ',' << axis + 1 << ',' << (k >= end) << ',' << applied_kind
          << ',' << applied.p << ',' << applied.v << ',' << applied.kp << ',' << applied.kd << ',' << applied.t
          << ',' << bytes(applied_frame) << ',' << feedback_valid << ',' << sampled * dt << ',' << received * dt
          << ',' << (feedback_valid ? now - sampled * dt : -1.) << ',' << reported.p << ',' << reported.v
          << ',' << reported.t << ',' << unsigned(reported.status) << ',' << estimate
          << ',' << (std::abs(estimate) > pars[axis].motor.mapping.t) << ',' << peak_speed << ',' << peak_displacement
          << ',' << state.contact_torque << ',' << penetration << ',' << observed_high - observed_low << ',' << guard_violation;
        for (const auto & motor : motors) {
          trace << ',' << motor.state().position << ',' << motor.state().velocity << ',' << motor.state().motor_torque
            << ',' << unsigned(motor.status()) << ',' << motor.commands();
        }
        trace << '\n';
      }
      if (k != finish) {for (auto & motor : motors) {motor.advance((k + 1) * dt);}}
    }
    if (!disabled || !commands.empty() || !feedbacks.empty() || motors[axis].status() != 0 ||
      motors[axis].commands() != expected_mit_count || !feedback_valid || reported.status != 0 ||
      sampled < disable_sent + latency || received > finish || finish - (disable_sent + latency) != tail_ticks)
    {throw std::runtime_error("Incomplete model disable/tail or wrong MIT count");}
    std::cout << std::setprecision(17) << "{\"completed\":true,\"axis\":" << axis + 1
      << ",\"duration\":" << plan.duration << ",\"go_time\":" << arm_ticks * dt << ",\"end_time\":" << finish * dt
      << ",\"physics_hz\":" << PHYSICS_HZ << ",\"trace_hz\":200,\"direction\":" << direction
      << ",\"finite_stop_delay_ms\":" << delay_arg << ",\"finite_stop_wait_mode\":\"" << mode << "\""
      << ",\"net_static_drive\":" << direction * 37 * ff_step
      << ",\"prefix_only\":" << (plan.duration == 6. ? "true" : "false")
      << ",\"fixed_window_completed\":" << (end == planned_end ? "true" : "false")
      << ",\"observed_guards_passed\":" << (guard_violation ? "false" : "true")
      << ",\"first_guard_reason\":\"" << guard_reason << "\",\"first_guard_time\":" << first_guard_time
      << ",\"transit_reached\":" << (transit_reached ? "true" : "false")
      << ",\"input_end_time\":" << end * dt
      << ",\"peak_true_speed\":" << peak_speed << ",\"peak_true_displacement\":" << peak_displacement
      << ",\"peak_true_torque\":" << peak_torque << ",\"neutral_applied_time\":" << (neutral_before_disable ? (end + latency) * dt : -1.)
      << ",\"disable_submitted_time\":" << disable_sent * dt
      << ",\"disable_applied_time\":" << (disable_sent + latency) * dt
      << ",\"peak_reported_speed\":" << peak_reported_speed
      << ",\"peak_reported_displacement\":" << peak_reported_displacement
      << ",\"peak_reported_torque\":" << peak_reported_torque
      << ",\"peak_native_estimate\":" << peak_native_estimate
      << ",\"reported_extent_min\":" << observed_low << ",\"reported_extent_max\":" << observed_high
      << ",\"reported_extent\":" << observed_high - observed_low
      << ",\"first_contact_time\":" << first_contact_time << ",\"peak_penetration\":" << peak_penetration
      << ",\"peak_contact_torque\":" << peak_contact_torque << ",\"disable_tail_complete\":true"
      << ",\"scope\":\"fixed-input physics sensitivity only; no v7 plateau/stall classifier, real wall identification or hardware qualification\"}\n";
    return guard_violation ? 2 : 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
