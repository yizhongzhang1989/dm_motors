// Offline shared-physics model for the finite onset policy. No transport I/O.
#include "c_onset_probe.hpp"
#include "onset_host_timing.hpp"
#include "known_free_send_model.hpp"
#include "coupling.hpp"
#include "onset_coupled_step.hpp"
#include "finite_pulse_cutoff.hpp"
#include "momentum_brake.hpp"
#include "dm_motor_control/simulation/model.hpp"
#include "dm_motor_control/simulation/device.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>

using dm_motor::simulation::VirtualMotor;
constexpr double dt = 1. / 32000.;
void require(bool value, const std::string& message) {
  if (!value) throw std::runtime_error(message);
}
struct Application { int tick; size_t axis; dm_motor::Frame frame; };
struct Observation { int tick; int sampled; uint64_t sequence; dm_motor::Feedback feedback; };
struct OutputObservation { int requested, sampled, received, available; uint64_t sequence; double encoder, position; };
std::string frame_hex(const dm_motor::Frame& frame) {
  std::ostringstream s; s << std::hex << std::setfill('0');
  for (auto v : frame.data) s << std::setw(2) << unsigned(v);
  return s.str();
}

int main(int argc, char** argv) { try {
  require(argc == 4, "MODELS CASE OUTPUT_DIRECTORY required");
  const auto model = YAML::LoadFile(argv[1]), config = YAML::LoadFile(argv[2]);
  OnsetHostTiming host(config);
  require(config["offline_only"].as<bool>(), "Offline scope required");
  const std::string coupling_integrator = config["coupling_integrator"] ?
      config["coupling_integrator"].as<std::string>() : "held_force";
  require(coupling_integrator == "held_force" || coupling_integrator == "discrete_gradient",
          "Explicit offline coupling integrator required");
  const bool passive_coupling = coupling_integrator == "discrete_gradient";
  const int coupling_substeps = config["coupling_substeps"] ? config["coupling_substeps"].as<int>() : 1;
  require(coupling_substeps == 1 || (passive_coupling && (coupling_substeps == 2 || coupling_substeps == 4)),
          "Discrete coupling refinement1/2/4 only");
  const auto origins = config["origins"].as<std::vector<double>>();
  require(origins.size() == 2, "A and C origins required");
  const int direction = config["direction"].as<int>();
  const bool damped_a = config["damped_A"] ? config["damped_A"].as<bool>() : false;
  const std::string profile_name = config["profile"] ? config["profile"].as<std::string>() : "legacy_327";
  require(profile_name == "legacy_327" || profile_name == "historical_491_128", "Fixed profile required");
  const bool historical = profile_name == "historical_491_128";
  const int onset_axis = config["onset_axis"] ? config["onset_axis"].as<int>() : 3;
  require(onset_axis == 3 || (onset_axis == 1 && historical && damped_a), "Selected coupled onset witness");
  const bool joint_motion = config["onset_sensor"] && config["onset_sensor"].as<std::string>() == "output81_joint_motion";
  const bool output_motion = joint_motion || (config["onset_sensor"] && config["onset_sensor"].as<std::string>() == "output81_motion");
  require(!config["onset_sensor"] || output_motion, "Explicit output81 sensor required");
  require(!output_motion || onset_axis == 1, "Output witness belongs to A");
  const int native_age = output_motion ? config["native_source_age_ticks"].as<int>() : 0;
  const int native_phase = output_motion ? config["native_phase_ticks"].as<int>() : 0;
  const double native_scale = output_motion ? config["native_motion_scale"].as<double>() : 1.;
  const double native_noise = output_motion ? config["native_noise_amplitude"].as<double>() : 0.;
  require(native_age >= 0 && native_age <= 224 && native_phase >= 0 && native_phase < 256 &&
          (native_scale == 0. || native_scale == 1.) && native_noise >= 0. && native_noise <= .0002,
          "Explicit native sample-phase,0..7ms delivery, ideal/fixed sensor and bounded noise stress");
  // Recorded legacy source timing describes C feedback only. For the new A
  // witness use an explicit extra A age stress, never label it a measurement.
  const int a_onset_age = config["onset_a_feedback_age_ticks"] ? config["onset_a_feedback_age_ticks"].as<int>() : -1;
  require(onset_axis == 3 || !host.enabled || (a_onset_age >= 0 && a_onset_age <= 576),
          "A witness requires explicit0..18ms host feedback age stress");
  const bool c_reserve = config["c_travel_reserve"] ? config["c_travel_reserve"].as<bool>() : false;
  require(!c_reserve || onset_axis == 1, "C travel reserve only for opposed A witness");
  // Offline experimental controls only; the hardware policy/ABI is unchanged.
  const bool candidate = bool(config["candidate_c_damping_code"]) || bool(config["candidate_c_reserve"]) ||
                         bool(config["candidate_c_brake_damping_code"]);
  const int candidate_damping = candidate ? config["candidate_c_damping_code"].as<int>() : 128;
  const int candidate_brake_damping = config["candidate_c_brake_damping_code"] ?
      config["candidate_c_brake_damping_code"].as<int>() : candidate_damping;
  const double candidate_reserve = candidate ? config["candidate_c_reserve"].as<double>() : .006;
  const bool position_ramp = config["candidate_c_position_ramp"] && config["candidate_c_position_ramp"].as<bool>();
  const bool soft_takeup = config["candidate_c_soft_takeup"] && config["candidate_c_soft_takeup"].as<bool>();
  const bool split_drive = config["candidate_split_drive"] && config["candidate_split_drive"].as<bool>();
  const bool direct_a_drive = config["candidate_direct_a_drive"] && config["candidate_direct_a_drive"].as<bool>();
  const bool capped_direct_a = bool(config["candidate_direct_a_max_rise"]);
  const int a_rise_cap = capped_direct_a ? config["candidate_direct_a_max_rise"].as<int>() : 72;
  require(!capped_direct_a || (a_rise_cap == 40 && candidate && direct_a_drive && joint_motion &&
          candidate_reserve == .040), "Offline capped direct-A requires40codes, joint witness and40mrad reserve");
  const std::string delay_profile = config["candidate_delay_profile"] ?
      config["candidate_delay_profile"].as<std::string>() : "none";
  require(delay_profile == "none" || delay_profile == "c14_only" || delay_profile == "pulse80_14",
          "Explicit offline delayed-damping profile required");
  const bool delayed_c = delay_profile != "none", pulse_drive = delay_profile == "pulse80_14";
  const bool local_cutoff = bool(config["candidate_pulse_cutoff_lag_ticks"]);
  const int cutoff_lag = local_cutoff ? config["candidate_pulse_cutoff_lag_ticks"].as<int>() : 0;
  require(!local_cutoff || (pulse_drive && host.enabled && passive_coupling &&
          cutoff_lag >= 0 && cutoff_lag <= 320),
          "Offline local pulse cutoff requires pulse80/14, host timing, passive coupling and0..10ms lag");
  require(!delayed_c || (capped_direct_a && candidate_damping == 14 && candidate_brake_damping == 14),
          "Derived C14 requires capped direct-A and fixed loading/brake damping");
  const double active_travel_limit = capped_direct_a ? .050 : .020;
  const bool a_position_ramp = config["candidate_a_position_ramp"] && config["candidate_a_position_ramp"].as<bool>();
  require(!split_drive || (candidate && !position_ramp && candidate_damping == 128 &&
          candidate_brake_damping == 128 && candidate_reserve == .006),
          "Offline split drive requires original zero-P/damping/reserve settings");
  require(!direct_a_drive || (candidate && !split_drive && !position_ramp && candidate_damping == (delayed_c ? 14 : 128) &&
          candidate_brake_damping == (delayed_c ? 14 : 128) && (candidate_reserve == .006 || capped_direct_a)),
          "Offline direct-A drive requires exclusive zero-P/damping and explicit reserve settings");
  require(!a_position_ramp || (candidate && !direct_a_drive && !split_drive && !position_ramp &&
          candidate_damping == 128 && candidate_brake_damping == 128 && candidate_reserve == .010 &&
          std::abs(origins[0]) < 12.),
          "Offline A-P410 ramp requires exclusive C-neutral input and10mrad early reserve");
  require(!soft_takeup || position_ramp, "Soft takeup belongs only to the offline position ramp");
  const int a_loading_damping = config["candidate_a_loading_damping_code"] ?
      config["candidate_a_loading_damping_code"].as<int>() : 491;
  require(a_loading_damping == 491 || (position_ramp && (a_loading_damping == 655 || a_loading_damping == 819)),
          "Offline A loading damping491/655/819 only with position ramp");
  require(!position_ramp || (candidate && (candidate_damping == 128 || candidate_damping == 327) && candidate_brake_damping == 128 &&
          candidate_reserve == .010), "Offline native P164/0.03rad/s/20mrad-error-cap ramp requires selected damping");
  require(!candidate || (historical && damped_a && output_motion && c_reserve &&
          (candidate_damping == 128 || candidate_damping == 327 || (delayed_c && candidate_damping == 14)) &&
          (candidate_brake_damping == 128 || candidate_brake_damping == 327 || (delayed_c && candidate_brake_damping == 14)) &&
          (candidate_reserve == .006 || candidate_reserve == .010 || capped_direct_a)),
          "Explicit offline paired damping/reserve experiment only");
  require(!historical || damped_a, "Historical pair requires A damping");
  require(!host.enabled || historical, "Recorded timing requires fixed 491/128 pair");
  const int command_delay = config["command_delay_ticks"].as<int>();
  const int feedback_delay = config["feedback_delay_ticks"].as<int>();
  const int a_command_delay = config["a_command_delay_ticks"] ? config["a_command_delay_ticks"].as<int>() : command_delay;
  const int a_feedback_delay = config["a_feedback_delay_ticks"] ? config["a_feedback_delay_ticks"].as<int>() : feedback_delay;
  require(command_delay >= 1 && command_delay <= 192 && feedback_delay >= 1 && feedback_delay <= 192, "Fixed 0..6 ms transit domain");
  require(a_command_delay >= 1 && a_command_delay <= 192 && a_feedback_delay >= 1 && a_feedback_delay <= 192, "A transit domain");
  const int paused = config["pause_source_tick"].as<int>();
  require(paused == -1 || (paused >= 0 && paused < c_onset_probe::maximum_ticks), "Finite source interruption tick");
  const std::string controlled_profile=config["controlled_stop_profile"] ?
      config["controlled_stop_profile"].as<std::string>() : "none";
  const bool controlled_stop=controlled_profile!="none";
  const std::string controlled_trigger=config["controlled_stop_trigger"] ?
      config["controlled_stop_trigger"].as<std::string>() : "source_expiry";
  require(controlled_trigger=="source_expiry" || (controlled_stop && controlled_trigger=="policy_brake"),
          "Controlled stop trigger must be source expiry or explicit policy brake");
  const bool policy_controlled_stop=controlled_stop && controlled_trigger=="policy_brake";
  require(controlled_profile=="none" || controlled_profile=="native80_14" || controlled_profile=="momentum20",
          "Explicit finite controlled-stop profile required");
  require(bool(config["controlled_stop_ticks"])==controlled_stop,"Controlled-stop duration requires its explicit profile");
  require(!controlled_stop || (pulse_drive && local_cutoff && !config["source_loss_brake_ticks"] &&
          config["controlled_stop_ticks"].as<int>()==16000 && (policy_controlled_stop ? paused==-1 : paused>0)),
          "Separate500ms controlled stop requires pulse cutoff and source interruption");
  const bool momentum_stop=controlled_profile=="momentum20";
  const bool source_loss_brake = bool(config["source_loss_brake_ticks"]) || controlled_stop;
  const int brake_window=controlled_stop ? 16000 : 448;
  const std::string source_brake_profile = config["source_loss_brake_profile"] ?
      config["source_loss_brake_profile"].as<std::string>() : "historical_491_128";
  require(source_brake_profile == "historical_491_128" ||
          (source_loss_brake && source_brake_profile == "doubled_983_256") ||
          (source_loss_brake && pulse_drive && source_brake_profile == "delay_80_14"),
          "Explicit offline source brake profile required");
  require(!source_loss_brake || !delayed_c || (pulse_drive && source_brake_profile == "delay_80_14"),
          "Derived delayed-damping source brake must keep the selected80/14 pair");
  const bool doubled_source_brake = source_brake_profile == "doubled_983_256";
  const int brake_dispatch_delay = source_loss_brake ? config["source_loss_brake_dispatch_delay_ticks"].as<int>() : 0;
  require(!source_loss_brake || ((controlled_stop || config["source_loss_brake_ticks"].as<int>() == 448) && capped_direct_a && (policy_controlled_stop || paused > 0) &&
          (brake_dispatch_delay == 0 || brake_dispatch_delay == 128)),
          "Offline source-expiry brake requires capped direct-A,14ms window,0/4ms dispatch lag");
  const int omit_enable = config["omit_enable_axis"] ? config["omit_enable_axis"].as<int>() : 0;
  require(omit_enable == 0 || (paused == 0 && (omit_enable == 1 || omit_enable == 3)), "Missing enable only in startup-source-failure test");
  std::array<dm_motor::simulation::DeviceParameters, 2> parameters;
  std::ofstream effective(std::string(argv[3]) + "/effective.yaml");
  YAML::Node effective_values;
  for (size_t i = 0; i < 2; ++i) {
    auto values = dm_motor::simulation::motor_model_values(model, i == 0 ? "motor_1" : "motor_3");
    values["initial_position"] = origins[i]; values["initial_velocity"] = 0.;
    // VirtualMotor's configured cap remains32kHz; explicit coupling endpoints
    // subdivide each outer tick for the convergence check.
    values["integration_step"] = dt;
    effective_values[i == 0 ? "motor_1" : "motor_3"] = values;
    auto& p = parameters[i]; p = dm_motor::simulation::device_parameters(values);
    p.motor.id = i == 0 ? 1 : 3; p.motor.master = 0; p.motor.mode = dm_motor::Mode::Mit;
    require(p.motor.mapping.p == 12.5 && p.motor.mapping.v == 50 && p.motor.mapping.t == 10 && p.persistence_file.empty(), "Exact codec and no persistence");
    require(p.physics.gravity_torque == 0 && p.physics.load_torque == 0 && p.physics.joint_stiffness == 0, "Unselected external load");
  }
  effective << effective_values;
  std::array<VirtualMotor, 2> motors{{VirtualMotor(parameters[0]), VirtualMotor(parameters[1])}};
  const auto shaft = model["couplings"]["ac"];
  three_motor_rig::Coupling link;
  link.stiffness = shaft["stiffness"].as<double>(); link.damping = shaft["damping"].as<double>();
  link.half_gap = config["zero_gap"].as<bool>() ? 0. : shaft["half_gap"].as<double>();
  const int phase = config["gap_phase"].as<int>(); require(std::abs(phase) <= 1, "Gap phase");
  link.offset = origins[0] + origins[1] - phase * link.half_gap; link.validate();
  const int enable_sent = 3200, source_start = enable_sent + (damped_a ? std::max(command_delay, a_command_delay) : command_delay) + 128;
  auto packet = [&](size_t axis) {
    const int id = axis == 0 ? 1 : 3;
    auto value = dm_motor::decode_feedback(dm_motor::feedback_frame(id, 0, motors[axis].feedback(), parameters[axis].motor.mapping), id, 0, parameters[axis].motor.mapping);
    require(bool(value), "Feedback codec"); return *value;
  };
  const double c_baseline = packet(1).p;
  double position_reference = origins[1], position_speed = .006;
  bool takeup_moving = false;
  int takeup_samples = 0;
  uint64_t takeup_sequence = 0;
  c_onset_probe::Policy policy(source_start * dt, packet(onset_axis == 1 ? 0 : 1).p, direction,
      historical ? c_onset_probe::Historical491128 : c_onset_probe::Legacy327,
      joint_motion ? c_onset_probe::OpposedAJointMotion : output_motion ? c_onset_probe::OpposedAOutputMotion :
      onset_axis == 1 ? c_onset_probe::OpposedAAxisOnset : c_onset_probe::CAxisOnset);
  std::deque<Application> applications;
  auto schedule = [&](Application application) {
    auto place = std::upper_bound(applications.begin(), applications.end(), application.tick,
        [](int tick, const Application& other) { return tick < other.tick; });
    applications.insert(place, application);
  };
  std::deque<Observation> observations, a_observations;
  std::array<std::deque<Observation>,2> history;
  auto historical_feedback = [&](size_t axis,int cutoff) {
    const auto& lane=history[axis];
    auto it=std::upper_bound(lane.begin(),lane.end(),cutoff,[](int t,const Observation& v){return t<v.tick;});
    require(it!=lane.begin(), "Feedback cutoff before retained history");
    return *--it;
  };
  std::optional<Observation> latest, latest_a;
  std::deque<OutputObservation> native_observations;
  std::optional<OutputObservation> last_native;
  uint64_t native_sequence = 0;
  std::vector<std::array<dm_motor::Command,2>> generated;
  std::vector<int> generated_at;
  surface_research::KnownFreeSendModel a_boundary(std::string(argv[3]) + "/A-residual.csv", damped_a, source_loss_brake || local_cutoff);
  surface_research::FinitePulseCutoff pulse_cutoff(192);
  std::optional<dm_motor::Command> cutoff_low;
  int cutoff_fallback_tick = -1, cutoff_rejected = 0;
  std::ofstream cutoff_events, cutoff_sends;
  if (local_cutoff) {
    cutoff_events.open(std::string(argv[3])+"/pulse-events.csv");
    cutoff_sends.open(std::string(argv[3])+"/pulse-cutoff.csv");
    require(bool(cutoff_events) && bool(cutoff_sends),"Pulse execution traces");
    cutoff_events << std::setprecision(17) << "time,event,source_tick,deadline\n";
    cutoff_sends << std::setprecision(17) << "time,axis,source_tick,source_time,frame,feedback_sample,feedback_arrived,q,v,full\n";
  }
  dm_motor::Command held{};
  std::array<double, 2> speed{}, travel{}, torque{};
  double max_full = 0.;
  double max_coupling_residual = 0., max_coupling_work_residual = 0., coupling_dissipation = 0.;
  int max_coupling_iterations = 0;
  int max_coupling_depth = 0;
  uint64_t coupling_steps = 0;
  double minimum_coupling_step = dt;
  bool failed = false, fd_sent = false, nominal_done = false;
  std::array<bool, 2> fd_applied{{!damped_a, false}};
  int disabled_tick = -1, fd_sent_tick = -1, failure_tick = -1, next_source = 0;
  int loss_brake_started = -1, loss_brake_rows = 0;
  std::string failure;
  auto send_fd = [&](int tick) {
    if (!fd_sent) { fd_sent = true; fd_sent_tick = tick;
      if (local_cutoff) {
        pulse_cutoff.stop(tick);
        cutoff_events<<tick*dt<<",stop,-1,"<<pulse_cutoff.deadline()*dt<<'\n';
      }
      if (damped_a) { a_boundary.withdraw(tick); schedule({tick + a_command_delay, 0, dm_motor::special_frame(1, 0xfd)}); }
      schedule({tick + command_delay, 1, dm_motor::special_frame(3, 0xfd)}); }
  };
  auto fail = [&](int tick, const std::string& reason) {
    if (!failed) { failed = true; failure_tick = tick; failure = reason; send_fd(tick); }
  };
  auto source_expired = [&](int tick) {
    if (!source_loss_brake) send_fd(tick);
    else if (!fd_sent && loss_brake_started < 0) loss_brake_started = tick;
  };
  std::ofstream trace(std::string(argv[3]) + "/trace.csv"), commands(std::string(argv[3]) + "/commands.csv");
  std::ofstream codes(std::string(argv[3]) + "/codes.csv");
  std::ofstream lifecycle(std::string(argv[3]) + "/lifecycle.csv");
  std::ofstream native_log;
  if(output_motion) {
    native_log.open(std::string(argv[3])+"/native-output.csv");
    require(bool(native_log),"Native observation log");
    native_log<<std::setprecision(17)<<"source_tick,decision,sequence,requested,sampled,received,available,encoder,position\n";
  }
  std::ofstream dispatches;
  std::ofstream loss_brake_log;
  std::ofstream loss_feedback_log;
  if(source_loss_brake) {
    loss_brake_log.open(std::string(argv[3])+"/source-loss-brake.csv");
    loss_feedback_log.open(std::string(argv[3])+"/source-loss-feedback.csv");
    require(bool(loss_brake_log) && bool(loss_feedback_log),"Source-loss brake and feedback trace");
    loss_brake_log<<std::setprecision(17)<<"decision,send,apply,axis,frame,feedback_sample,feedback_arrived,q,v,full";
    if(controlled_stop)loss_brake_log<<",common_velocity,requested_torque";
    loss_brake_log<<'\n';
    loss_feedback_log<<std::setprecision(17)<<"sampled,arrived,axis,frame\n";
  }
  if(host.enabled) {
    dispatches.open(std::string(argv[3])+"/dispatches.csv");
    require(bool(dispatches),"Dispatch trace");
    dispatches<<std::setprecision(17)<<"time,axis,source_tick,source_time,frame,feedback_sample,feedback_arrived,q,v,full\n";
  }
  require(bool(trace) && bool(commands) && bool(effective) && bool(codes) && bool(lifecycle), "Output files");
  lifecycle << std::setprecision(17) << "time,axis,frame,status\n";
  codes << std::setprecision(17) << "time,source_tick,c_frame,a_frame,cvcode,ckd,ctcode,avcode,akd,atcode,a_receive,a_q,a_v,a_full\n";
  trace << std::setprecision(17) << "time,qa,va,ta,qc,vc,tc,status_c,link_torque,link_energy\n";
  commands << std::setprecision(17) << "time,source_tick,phase,reason,code,feedback_sample,feedback_arrived,q,v,full\n";
  int k = 0;
  for (; k <= 8 * 32000; ++k) {
    const double now = k * dt;
    while (!applications.empty() && applications.front().tick <= k) {
      const auto item = applications.front(); applications.pop_front();
      motors[item.axis].receive(item.frame, now);
      lifecycle << now << ',' << (item.axis == 0 ? 1 : 3) << ',' << frame_hex(item.frame) << ',' << unsigned(motors[item.axis].status()) << '\n';
      if (item.frame.data[0] == 255 && item.frame.data[7] == 253) fd_applied[item.axis] = true;
      if (fd_sent && fd_applied[0] && fd_applied[1] && disabled_tick < 0 && motors[0].status() == 0 && motors[1].status() == 0) disabled_tick = k;
      if (item.axis == 0) continue;
      if (item.frame.data[0] == 255 && item.frame.data[7] == 253) { held = {}; }
      else if (!(item.frame.data[0] == 255 && item.frame.data[7] == 252)) held = dm_motor::decode_mit(item.frame, parameters[1].motor.mapping);
    }
    if (k == enable_sent && !fd_sent) {
      if (damped_a) {
        schedule({k + a_command_delay, 0, dm_motor::mit_frame(1, {}, parameters[0].motor.mapping)});
        if (omit_enable != 1) schedule({k + a_command_delay, 0, dm_motor::special_frame(1, 0xfc)});
      }
      schedule({k + command_delay, 1, dm_motor::mit_frame(3, {}, parameters[1].motor.mapping)});
      if (omit_enable != 3) schedule({k + command_delay, 1, dm_motor::special_frame(3, 0xfc)});
    }
    if (paused == 0 && k == enable_sent + 1600 && !fd_sent) send_fd(k); // No first target: independent 50 ms enable/start deadline.
    if (k % 64 == 0) {
      observations.push_back({k + feedback_delay, k, uint64_t(k / 64 + 1), packet(1)});
      if (damped_a) a_observations.push_back({k + a_feedback_delay, k, uint64_t(k / 64 + 1), packet(0)});
      if(source_loss_brake) for(size_t axis=0;axis<2;++axis) {
        const auto frame=dm_motor::feedback_frame(axis==0?1:3,0,motors[axis].feedback(),parameters[axis].motor.mapping);
        loss_feedback_log<<now<<','<<(k+(axis==0?a_feedback_delay:feedback_delay))*dt<<','<<(axis==0?1:3)<<','<<frame_hex(frame)<<'\n';
      }
    }
    const int native_first = source_start + native_phase + a_command_delay;
    if(output_motion && !fd_sent && k >= native_first && (k-native_first)%256 == 0) {
      const auto sequence=++native_sequence;
      const double encoder=motors[0].encoder_position();
      // This is an explicit sensor hypothesis, not a calibrated rotor/output
      // transfer. Fixed-output cases test under-reporting with the same plant.
      const double noise=(sequence%2 ? -1. : 1.)*native_noise;
      const double position=double(float(origins[0]+native_scale*(encoder-origins[0])+noise));
      native_observations.push_back({k-a_command_delay,k,k+a_feedback_delay,
                                    k+a_feedback_delay+native_age,sequence,encoder,position});
    }
    while (!a_observations.empty() && a_observations.front().tick <= k) { latest_a = a_observations.front(); a_observations.pop_front(); if(host.enabled)history[0].push_back(*latest_a); }
    while (!observations.empty() && observations.front().tick <= k) { latest = observations.front(); observations.pop_front(); if(host.enabled)history[1].push_back(*latest); }
    if(host.enabled)for(auto& lane:history)while(lane.size()>1024)lane.pop_front();
    const bool source_due=host.enabled ? next_source<=c_onset_probe::maximum_ticks && k==source_start+host.decision_tick(next_source) : k>=source_start && (k-source_start)%64==0;
    if (source_due && !fd_sent && loss_brake_started<0) {
      const int tick = host.enabled ? next_source : (k - source_start) / 64;
      if (paused < 0 || tick < paused) {
        if(host.enabled)latest=historical_feedback(1,k-host.feedback_age(tick));
        if(host.enabled && onset_axis == 1)latest_a=historical_feedback(0,k-a_onset_age);
        require(latest && k - latest->tick < 640, "Fresh model feedback");
        if(output_motion) {
          if(joint_motion) {
            require(latest_a && k-latest_a->tick<640,"Fresh compact support for native motion");
            policy.observe(latest_a->tick*dt,latest_a->sequence,latest_a->feedback.p,latest_a->feedback.v);
          }
          while(!native_observations.empty() && native_observations.front().available <= k) {
            const auto v=native_observations.front();native_observations.pop_front();last_native=v;
            require(k-v.received < 640,"Fresh output motion sample");
            policy.observe_output(v.received*dt,v.sequence,v.position);
            native_log<<tick<<','<<now<<','<<v.sequence<<','<<v.requested*dt<<','<<v.sampled*dt<<','
                      <<v.received*dt<<','<<v.available*dt<<','<<v.encoder<<','<<v.position<<'\n';
          }
          require(k-source_start < 1600 || (last_native && k-last_native->received < 640),
                  "Native observer startup/freshness");
        } else {
          const auto& witness = onset_axis == 1 ? latest_a : latest;
          require(witness && k - witness->tick < 640, "Fresh onset witness feedback");
          policy.observe(witness->tick * dt, witness->sequence, witness->feedback.p, witness->feedback.v);
        }
        if (c_reserve && std::abs(latest->feedback.p - c_baseline) >= candidate_reserve)
          policy.brake_for_travel_reserve();
        auto target = joint_motion ? policy.at_observed(tick,now) : policy.at(tick); ++next_source;
        if (candidate) target.damping_code = target.phase == c_onset_probe::Brake || target.phase == c_onset_probe::Done ?
            candidate_brake_damping : candidate_damping;
        if (position_ramp || a_position_ramp) target.torque_code = target.velocity_code == 2048 ? 2047 : 2048;
        if (position_ramp && target.phase == c_onset_probe::Ramp) target.a_damping_code = a_loading_damping;
        if (pulse_drive) {
          target.a_damping_code = 80;
          target.a_torque_code = tick%2 ? 2047 : 2048;
        }
        if (split_drive && target.phase == c_onset_probe::Ramp) {
          // Same total directed feedforward increment as the old C-only ramp.
          // Distribute one third to A to reduce the load carried by the shaft.
          // This is an active two-axis diagnostic, not an external-force test.
          const int a_rise = (1 + (tick-c_onset_probe::prefix_ticks)/20) / 3;
          target.torque_code -= direction * a_rise;
          target.a_torque_code -= direction * a_rise;
        }
        if (direct_a_drive && target.phase == c_onset_probe::Ramp) {
          // Remove C's complete ramp, and apply the optional40code cap only
          // to A. C retains neutral damping; this is actuator excitation.
          const int a_rise = 1 + (tick-c_onset_probe::prefix_ticks)/20;
          target.torque_code -= direction * a_rise;
          const int directed_rise = pulse_drive ?
              (tick-c_onset_probe::prefix_ticks < 3 ? 40 : 5) : std::min(a_rise,a_rise_cap);
          target.a_torque_code -= direction * directed_rise;
        }
        if (target.phase == c_onset_probe::Done) { nominal_done = true; send_fd(k); }
        else {
          dm_motor::Command desired; desired.kp = 0; desired.v = 0;
          if (position_ramp && target.phase == c_onset_probe::Ramp) {
            double reference = origins[1] + direction * .030 * (tick-c_onset_probe::prefix_ticks) * c_onset_probe::step;
            if (soft_takeup) {
              // Compact A movement only changes the loading trajectory. It
              // cannot qualify output motion or stop the native81 witness.
              require(bool(latest_a), "Takeup requires fresh A feedback");
              if (latest_a->sequence != takeup_sequence) {
                takeup_sequence = latest_a->sequence;
                const double directed = -direction * (latest_a->feedback.v + 50. / 4095.);
                takeup_samples = directed >= 2 * c_onset_probe::velocity_bin - 1e-12 ? takeup_samples+1 : 0;
                if (takeup_samples >= 2) takeup_moving = true;
              }
              if (takeup_moving) position_speed = std::min(.030,position_speed+.00048);
              if (tick > c_onset_probe::prefix_ticks) position_reference += direction * position_speed * c_onset_probe::step;
              reference = position_reference;
            }
            const double capped = latest->feedback.p + direction * (soft_takeup ? .016 : .020);
            desired.p = direction > 0 ? std::min(reference,capped) : std::max(reference,capped);
            desired.kp = (164 + .5) * 500 / 4095.;
          }
          if (historical) desired.v = (target.velocity_code + .5) * 100 / 4095. - 50.;
          desired.kd = (target.damping_code + .5) * 5 / 4095.;
          desired.t = (target.torque_code + .5) * 20 / 4095. - 10.;
          const auto frame = dm_motor::mit_frame(3, desired, parameters[1].motor.mapping);
          const auto decoded = dm_motor::decode_mit(frame, parameters[1].motor.mapping);
          const double selected_kp = position_ramp && target.phase == c_onset_probe::Ramp ? 164 * 500. / 4095. : 0.;
          require(decoded.kp == selected_kp && std::abs(decoded.t - (target.torque_code * 20. / 4095. - 10.)) < 1e-12, "Exact selected native codes");
          const double full = decoded.kp * (decoded.p - latest->feedback.p) + decoded.kd * (decoded.v - latest->feedback.v) + decoded.t;
          max_full = std::max(max_full, std::abs(full)); if (std::abs(full) > .8) fail(k, "full_native");
          if (!failed && !host.enabled) schedule({k + command_delay, 1, frame});
          std::string a_hex; double a_full_record = 0.;
          dm_motor::Command saved_a;
          if (damped_a && !failed) {
            require(latest_a && k - latest_a->tick < 640, "Fresh A feedback");
            dm_motor::Command a_command; a_command.kd = 1.; a_command.t = 50. / 4095.;
            if (historical) {
              a_command.v = (target.a_velocity_code + .5) * 100 / 4095. - 50.;
              a_command.kd = (target.a_damping_code + .5) * 5 / 4095.;
              a_command.t = target.a_torque_code * 20. / 4095. - 10.;
            }
            const auto& av = latest_a->feedback;
            if (a_position_ramp && target.phase == c_onset_probe::Ramp) {
              // The local A position loop can withdraw force before a new
              // host observation returns. Only an offline input hypothesis.
              const double reference = origins[0] - direction * .030 *
                  (tick-c_onset_probe::prefix_ticks) * c_onset_probe::step;
              const double capped = av.p - direction * .009;
              a_command.p = direction < 0 ? std::min(reference,capped) : std::max(reference,capped);
              a_command.kp = (410 + .5) * 500 / 4095.;
            }
            dm_motor_bilateral_control::Sample sample{latest_a->tick * dt, av.p, av.v, av.t, latest_a->sequence};
            saved_a=a_command;
            auto preview_a=a_command;
            if(host.enabled)preview_a.t=(target.a_torque_code+.5)*20/4095.-10.;
            auto a_frame = host.enabled ? dm_motor::mit_frame(1,preview_a,parameters[0].motor.mapping) : a_boundary.apply(dm_motor::mit_frame(1, a_command, parameters[0].motor.mapping), a_command, sample, av.p, k, k, true);
            const auto a_decoded = dm_motor::decode_mit(a_frame, parameters[0].motor.mapping);
            double a_full = a_decoded.kd * (a_decoded.v - av.v) + a_decoded.t;
            if (a_position_ramp) a_full += a_decoded.kp * (a_decoded.p - av.p);
            a_hex = frame_hex(a_frame); a_full_record = a_full;
            max_full = std::max(max_full, std::abs(a_full));
            if (std::abs(a_full) > .8) fail(k, "A_full_native");
            else if(!host.enabled) schedule({k + a_command_delay, 0, a_frame});
          }
          if(host.enabled) {generated.push_back({saved_a,desired});generated_at.push_back(k);}
          commands << now << ',' << tick << ',' << target.phase << ',' << target.reason << ',' << target.torque_code << ',' << latest->sampled * dt << ',' << latest->tick * dt << ',' << latest->feedback.p << ',' << latest->feedback.v << ',' << full << '\n';
          codes << now << ',' << tick << ',' << frame_hex(frame) << ',' << a_hex << ',' << target.velocity_code << ',' << target.damping_code << ',' << target.torque_code << ',' << target.a_velocity_code << ',' << target.a_damping_code << ',' << target.a_torque_code << ',' << (latest_a ? latest_a->tick * dt : 0.) << ',' << (latest_a ? latest_a->feedback.p : 0.) << ',' << (latest_a ? latest_a->feedback.v : 0.) << ',' << a_full_record << '\n';
          if(policy_controlled_stop && target.phase==c_onset_probe::Brake && !fd_sent)
            loss_brake_started=k;
        }
      } else if (paused > 0 && tick >= paused + 10) source_expired(k); // 22 ms from last target, then command transit.
    }
    if(host.enabled && paused>0 && int(generated.size())==paused && !fd_sent && k>=generated_at.back()+704)source_expired(k);
    // Execution-side hypothesis: the low target was staged before the first
    // high send. Local servicing has an explicit injected lag, independent of
    // source/DDS delivery. Motor transit still occurs AFTER this send event.
    if (local_cutoff && !fd_sent && loss_brake_started<0 && pulse_cutoff.low_due(k) &&
        k>=pulse_cutoff.deadline()+cutoff_lag) {
      require(bool(cutoff_low),"Cutoff low target must be staged before high output");
      if (!latest_a || k-latest_a->tick>=640) fail(k,"pulse_cutoff_feedback");
      else {
        const auto& av=latest_a->feedback;
        dm_motor_bilateral_control::Sample sample{latest_a->tick*dt,av.p,av.v,av.t,latest_a->sequence};
        auto frame=a_boundary.apply(dm_motor::mit_frame(1,*cutoff_low,parameters[0].motor.mapping),
            *cutoff_low,sample,av.p,k,k,true,"model-cutoff","model-cutoff-publisher");
        const auto decoded=dm_motor::decode_mit(frame,parameters[0].motor.mapping);
        const double full=decoded.kd*(decoded.v-av.v)+decoded.t;
        max_full=std::max(max_full,std::abs(full));
        if(std::abs(full)>.8) fail(k,"pulse_cutoff_full_native");
        else {
          schedule({k+a_command_delay,0,frame});pulse_cutoff.low_sent(k);cutoff_fallback_tick=k;
          cutoff_events<<now<<",fallback,-1,"<<pulse_cutoff.deadline()*dt<<'\n';
          cutoff_sends<<now<<",1,-1,"<<now<<','<<frame_hex(frame)<<','<<latest_a->sampled*dt<<','
              <<latest_a->tick*dt<<','<<av.p<<','<<av.v<<','<<full<<'\n';
        }
      }
    }
    while(host.enabled && host.next_send<host.sends.size() && host.sends[host.next_send].tick+source_start<=k) {
      const auto event=host.sends[host.next_send++];
      if(fd_sent || loss_brake_started>=0 || (paused>=0 && event.source>=paused))continue;
      require(event.source<int(generated.size()),"Dispatch without generated command");
      if(local_cutoff && event.axis==0 && event.source>=c_onset_probe::prefix_ticks) {
        const auto& selected=generated[event.source][0];
        const bool high=event.source<c_onset_probe::prefix_ticks+3 && -direction*selected.t>.18;
        require(selected.kp==0 && std::abs(selected.t)<.21,"Fixed pulse target scope");
        if(high) {
          const bool first=pulse_cutoff.start()<0;
          if(!pulse_cutoff.admit_high(k)) {
            ++cutoff_rejected;
            cutoff_events<<now<<",reject,"<<event.source<<','<<pulse_cutoff.deadline()*dt<<'\n';
            continue;
          }
          if(first) {
            cutoff_low=generated[event.source][0];
            cutoff_low->t+=direction*35*20./4095.;
            cutoff_events<<now<<",arm,"<<event.source<<','<<pulse_cutoff.deadline()*dt<<'\n';
          }
        } else if(!pulse_cutoff.closed()) {
          pulse_cutoff.low_sent(k);
          cutoff_events<<now<<",low,"<<event.source<<','<<pulse_cutoff.deadline()*dt<<'\n';
        }
      }
      const auto feedback=historical_feedback(event.axis,k-event.feedback_age);
      require(k-feedback.tick<640,"Fresh send-boundary feedback");
      const auto& desired=generated[event.source][event.axis];
      auto frame=dm_motor::mit_frame(event.axis==0?1:3,desired,parameters[event.axis].motor.mapping);
      if(event.axis==0) {
        const auto& av=feedback.feedback;
        dm_motor_bilateral_control::Sample sample{feedback.tick*dt,av.p,av.v,av.t,feedback.sequence};
        frame=a_boundary.apply(frame,desired,sample,av.p,k,generated_at[event.source],true);
      }
      const auto decoded=dm_motor::decode_mit(frame,parameters[event.axis].motor.mapping);
      const double full=decoded.kp*(decoded.p-feedback.feedback.p)+decoded.kd*(decoded.v-feedback.feedback.v)+decoded.t;
      max_full=std::max(max_full,std::abs(full));
      dispatches<<now<<','<<(event.axis==0?1:3)<<','<<event.source<<','<<generated_at[event.source]*dt<<','<<frame_hex(frame)<<','<<feedback.sampled*dt<<','<<feedback.tick*dt<<','<<feedback.feedback.p<<','<<feedback.feedback.v<<','<<full<<'\n';
      if(std::abs(full)>.8)fail(k,"dispatch_full_native");
      else schedule({k+(event.axis==0?a_command_delay:command_delay),size_t(event.axis),frame});
    }
    if(loss_brake_started>=0 && !fd_sent) {
      const int elapsed=k-loss_brake_started;
      if(elapsed>=brake_window) send_fd(k);
      else if(elapsed>=brake_dispatch_delay && (elapsed-brake_dispatch_delay)%64==0) {
        // Mechanical hypothesis: an independent owner has fenced the failed
        // source. Real driver ownership and dispatch are not supplied here.
        const int phase=(elapsed-brake_dispatch_delay)/64;
        double momentum_velocity=0.;std::array<double,2> momentum_torque{};
        if(momentum_stop) {
          if(!latest_a || !latest || k-latest_a->tick>=640 || k-latest->tick>=640)fail(k,"source_brake_feedback");
          else {
            const double va=latest_a->feedback.v+50./4095.,vc=latest->feedback.v+50./4095.;
            momentum_velocity=surface_research::MomentumBrake::velocity(va,vc);
            momentum_torque=surface_research::MomentumBrake::torques(va,vc);
          }
        }
        for(size_t axis=0;axis<2 && !fd_sent;++axis) {
          const auto& observed=axis==0?latest_a:latest;
          if(!observed || k-observed->tick>=640) {fail(k,"source_brake_feedback");break;}
          const auto& v=observed->feedback;
          const int velocity=phase%2?2048:2047;
          const int damping=axis==0?(pulse_drive?80:doubled_source_brake?983:491):(pulse_drive?14:doubled_source_brake?256:128);
          const int feedforward=axis==0?(pulse_drive?(phase%2?2047:2048):doubled_source_brake?(phase%2?2045:2050):(phase%2?2046:2049)):
              (phase%2?2047:2048);
          dm_motor::Command desired;
          desired.v=(velocity+.5)*100/4095.-50.;
          desired.kd=(damping+.5)*5/4095.;
          desired.t=feedforward*20/4095.-10.;
          auto preview=desired;preview.t=(feedforward+.5)*20/4095.-10.;
          if(momentum_stop) {
            desired.v=0.;desired.kd=0.;desired.t=momentum_torque[axis];preview=desired;
            if(axis==1) {
              // C has no selected broker residual correction. Nearest code,
              // with alternating adjacent neutral codes at exactly zero.
              const int code=std::abs(desired.t)<1e-14 ? (phase%2?2047:2048) :
                  static_cast<int>(std::llround((desired.t+10)*4095/20));
              preview.t=(code+.5)*20/4095.-10.;
            }
          }
          auto frame=dm_motor::mit_frame(axis==0?1:3,preview,parameters[axis].motor.mapping);
          if(axis==0) {
            dm_motor_bilateral_control::Sample sample{observed->tick*dt,v.p,v.v,v.t,observed->sequence};
            frame=a_boundary.apply(frame,desired,sample,v.p,k,k,true,"model-guardian-brake","model-guardian-publisher");
          }
          const auto decoded=dm_motor::decode_mit(frame,parameters[axis].motor.mapping);
          const double full=decoded.kd*(decoded.v-v.v)+decoded.t;
          max_full=std::max(max_full,std::abs(full));
          if(std::abs(full)>.8) {fail(k,"source_brake_full_native");break;}
          const int application=k+(axis==0?a_command_delay:command_delay);
          schedule({application,axis,frame});++loss_brake_rows;
          loss_brake_log<<loss_brake_started*dt<<','<<now<<','<<application*dt<<','<<(axis==0?1:3)<<','<<frame_hex(frame)<<','<<observed->sampled*dt<<','<<observed->tick*dt<<','<<v.p<<','<<v.v<<','<<full;
          if(controlled_stop)loss_brake_log<<','<<momentum_velocity<<','<<desired.t;
          loss_brake_log<<'\n';
        }
      }
    }
    const auto force = link.evaluate(motors[0].state().position, motors[0].state().velocity, motors[1].state().position, motors[1].state().velocity);
    if (!passive_coupling) {
      motors[0].external_torque(force.torque1, 2 * dt, now); motors[1].external_torque(force.torque3, 2 * dt, now);
    }
    for (size_t i = 0; i < 2; ++i) {
      const auto& s = motors[i].state();
      require(std::isfinite(s.position) && std::isfinite(s.velocity) && std::isfinite(s.motor_torque), "Finite physics");
      speed[i] = std::max(speed[i], std::abs(s.velocity)); travel[i] = std::max(travel[i], std::abs(s.position - origins[i])); torque[i] = std::max(torque[i], std::abs(s.motor_torque));
      if (std::abs(s.velocity) >= .5) fail(k, "true_speed");
      if (std::abs(s.position - origins[i]) >= (disabled_tick < 0 ? active_travel_limit : .20)) fail(k, "true_travel");
      if (std::abs(s.motor_torque) >= .8) fail(k, "true_motor_torque");
    }
    require(motors[0].status() <= 1 && motors[1].status() <= 1, "No device fault status");
    if (!damped_a) require(motors[0].status() == 0, "A remains disabled");
    else if (k >= source_start && !fd_sent && paused != 0)
      require(motors[0].status() == 1 && motors[1].status() == 1, "Both enabled before source starts");
    if (k % 16 == 0) trace << now << ',' << motors[0].state().position << ',' << motors[0].state().velocity << ',' << motors[0].state().motor_torque << ',' << motors[1].state().position << ',' << motors[1].state().velocity << ',' << motors[1].state().motor_torque << ',' << unsigned(motors[1].status()) << ',' << force.torque3 << ',' << force.energy << '\n';
    if (disabled_tick >= 0 && k - disabled_tick >= 67200) break;
    if (passive_coupling) {
      for (int sub = 0; sub < coupling_substeps; ++sub) {
        const auto step = surface_research::coupled_step(motors, link,
            (k + double(sub) / coupling_substeps) * dt,
            (k + double(sub + 1) / coupling_substeps) * dt);
        max_coupling_residual = std::max(max_coupling_residual, std::abs(step.force_residual));
        max_coupling_work_residual = std::max(max_coupling_work_residual, std::abs(step.work_residual));
        coupling_dissipation += step.dissipation;
        max_coupling_iterations = std::max(max_coupling_iterations, step.iterations);
        max_coupling_depth = std::max(max_coupling_depth, step.depth);
        coupling_steps += step.accepted_steps;
        minimum_coupling_step = std::min(minimum_coupling_step, step.minimum_step);
      }
    } else for (auto& motor : motors) motor.advance((k + 1) * dt);
  }
  require(disabled_tick >= 0 && k - disabled_tick >= 67200 && motors[1].status() == 0 && motors[0].status() == 0, "Complete disabled tail");
  std::ofstream result(std::string(argv[3]) + "/RESULT.json");
  result << std::setprecision(17) << "{\"completed\":" << (!failed ? "true" : "false")
         << ",\"nominal_done\":" << (nominal_done ? "true" : "false") << ",\"reason\":" << policy.reason()
         << ",\"brake_tick\":" << policy.brake_tick() << ",\"source_start\":" << source_start * dt
         << ",\"fd_sent\":" << fd_sent_tick * dt << ",\"disabled\":" << disabled_tick * dt
         << ",\"finish\":" << k * dt << ",\"failure_tick\":" << failure_tick << ",\"failure\":" << std::quoted(failure)
         << ",\"max_full\":" << max_full << ",\"axes\":[";
  for (size_t i = 0; i < 2; ++i) { if (i) result << ','; result << "{\"speed\":" << speed[i] << ",\"travel\":" << travel[i] << ",\"torque\":" << torque[i] << '}'; }
  result << ']';
  if(source_loss_brake) result<<",\"source_loss_brake_started\":"<<(loss_brake_started<0?-1.:loss_brake_started*dt)
      <<",\"source_loss_brake_rows\":"<<loss_brake_rows;
  if(controlled_stop)result<<",\"controlled_stop_profile\":"<<std::quoted(controlled_profile)
      <<",\"controlled_stop_ticks\":"<<brake_window
      <<",\"controlled_stop_trigger\":"<<std::quoted(controlled_trigger);
  if(local_cutoff) result<<",\"pulse_cutoff\":{\"start\":"<<pulse_cutoff.start()*dt
      <<",\"deadline\":"<<pulse_cutoff.deadline()*dt<<",\"fallback\":"<<cutoff_fallback_tick*dt
      <<",\"rejected_high\":"<<cutoff_rejected<<",\"service_lag_ticks\":"<<cutoff_lag
      <<",\"execution_hypothesis_only\":true}";
  if(passive_coupling) result<<",\"coupling_integrator\":\"discrete_gradient\",\"coupling_substeps\":"<<coupling_substeps
      <<",\"coupling_max_force_residual\":"<<max_coupling_residual
      <<",\"coupling_max_work_residual\":"<<max_coupling_work_residual
      <<",\"coupling_dissipation\":"<<coupling_dissipation
      <<",\"coupling_max_iterations\":"<<max_coupling_iterations
      <<",\"coupling_max_event_depth\":"<<max_coupling_depth
      <<",\"coupling_steps\":"<<coupling_steps
      <<",\"coupling_minimum_step\":"<<minimum_coupling_step;
  result << ",\"hardware_admission\":false}\n";
  std::cout << "completed=" << !failed << " reason=" << policy.reason() << " failure=" << failure << '\n';
  return failed ? 2 : 0;
} catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; } }
