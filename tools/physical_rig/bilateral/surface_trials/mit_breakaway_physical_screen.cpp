// Offline only: actual native command codec + existing device/physics equations.
// A conditional prior screen, not a reconstruction or firmware calibration.
#include "dm_motor_control/simulation/model.hpp"
#include "onset_coupled_step.hpp"
#include "mit_breakaway_policy.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>
#include <set>

using namespace dm_motor;
using namespace dm_motor::simulation;

int main(int argc, char **argv) {
  try {
    if (argc != 7 && argc != 8) throw std::invalid_argument("models trace friction phase subdivision dynamics [omitted_sequences]");
    std::set<int> omitted, observed_omissions;
    if(argc==8)for(const auto&v:YAML::LoadFile(argv[7])){
      const int seq=v.as<int>();if(seq<1||seq>3001)throw std::invalid_argument("Omitted sequence range");
      omitted.insert(seq);
    }
    const auto document = YAML::LoadFile(argv[1]);
    const std::string friction = argv[3], dynamics = argv[6];
    const int phase = std::stoi(argv[4]), subdivision = std::stoi(argv[5]);
    if ((friction != "original" && friction != "zero") || std::abs(phase) > 1 ||
        (subdivision != 1 && subdivision != 2) || (dynamics != "prior" && dynamics != "instant"))
      throw std::invalid_argument("Unsupported conditional model case");
    const double h = 1. / (32000 * subdivision);
    std::array<DeviceParameters, 2> parameters;
    for (int i = 0; i < 2; ++i) {
      const int id = i == 0 ? 1 : 3;
      parameters[i] = device_parameters(motor_model_values(document, "motor_" + std::to_string(id)));
      auto &p = parameters[i];
      p.motor.id = id; p.motor.mode = Mode::Mit; p.integration_step = h;
      // P=0, no gravity and a relative link: arbitrary common coordinate origin
      // does not affect these equations. No real shaft zero is changed.
      p.physics.initial_position = 0; p.physics.initial_velocity = 0;
      if (friction == "zero")
        p.physics.coulomb_friction = p.physics.static_friction = p.physics.viscous_friction = 0;
      if (dynamics == "instant")
        p.velocity_delay = p.velocity_time_constant = p.physics.torque_time_constant = 0;
      if (!p.persistence_file.empty() || p.encoder_sample_period != 0 || p.encoder_noise_stddev != 0 ||
          p.physics.gravity_torque != 0 || p.physics.load_torque != 0)
        throw std::invalid_argument("Unsupported prior condition");
    }
    three_motor_rig::Coupling link;
    link.stiffness = document["couplings"]["ac"]["stiffness"].as<double>();
    link.damping = document["couplings"]["ac"]["damping"].as<double>();
    link.half_gap = document["couplings"]["ac"]["half_gap"].as<double>();
    link.offset = phase * link.half_gap;
    std::array<VirtualMotor, 2> motors{VirtualMotor(parameters[0]), VirtualMotor(parameters[1])};
    Frame a; a.id = 1; a.data = {0x7f, 0xff, 0x7f, 0xf0, 0, 0x33, 0x38, 0x02};
    const auto decoded = decode_mit(a, parameters[0].motor.mapping);
    if (decoded.kp != 0 || decoded.kd != 1) throw std::logic_error("A damping differs");
    mit_breakaway::Policy policy(.018);
    std::optional<mit_breakaway::Sample> sampled;
    std::optional<Frame> pending_c;
    std::optional<mit_breakaway::Sample> used_feedback;
    mit_breakaway::Phase pending_phase=mit_breakaway::Settle;
    int applied_ff=2047, applied_sequence=0, pending_sequence=0;
    int applied_kd=0,source_kd=491;
    double first_reduction=-1,first_neutral=-1;
    bool pending_stop=false;
    double c_stop_time=-1, commanded_force=0;
    const auto quantized=[&](int i) {
      const auto packet=feedback_frame(parameters[i].motor.id,0,motors[i].feedback(),parameters[i].motor.mapping);
      return *decode_feedback(packet,parameters[i].motor.id,0,parameters[i].motor.mapping);
    };
    std::ofstream trace(argv[2]);
    trace << std::setprecision(17)
          << "time,sequence,a_q,a_v,a_tau,a_report_v,c_q,c_v,c_tau,c_report_v,a_status,c_status,link_force,work_residual,phase,source_force,applied_ff,applied_sequence,used_acquisition,used_aq,used_cq,applied_kd,source_kd\n";
    double max_v[2]{}, max_q[2]{}, max_tau[2]{}, maximum_work_residual = 0;
    double failure_time = -1, failure_value = 0;
    int failure_axis = 0; std::string reason;
    bool stopped = false, a_off = false, c_off = false;
    int current_sequence = 0;
    const int rate = 32000 * subdivision;
    const auto step_at = [rate](double t) {return std::llround(t * rate);};
    for (long long n = 0; n < step_at(16.032); ++n) {
      const double t = double(n) / rate, end = double(n + 1) / rate;
      if (!stopped) {
        if (n == 0) {
          motors[0].receive(mit_frame(1, {}, parameters[0].motor.mapping), t);
          motors[0].receive(special_frame(1, 0xfc), t);
        }
        if (n >= step_at(.006) && !a_off && (n - step_at(.006)) % (rate / 500) == 0)
          motors[0].receive(a, t);
        if (n == step_at(.012)) {
          motors[1].receive(mit_frame(3, {}, parameters[1].motor.mapping), t);
          motors[1].receive(special_frame(3, 0xfc), t);
        }
        if (n % (rate/500)==0) {
          // Explicit 2ms acquisition delivery and 2ms target application delay.
          // Internal estimator/report filters remain inside each VirtualMotor.
          if (pending_stop) {
            motors[1].receive(special_frame(3,0xfd),t);c_off=true;c_stop_time=t;pending_stop=false;
          }
          if(pending_c && omitted.count(pending_sequence)){
            observed_omissions.insert(pending_sequence);pending_c.reset();
          }
          if (pending_c && !c_off) {
            const int ff=((pending_c->data[6]&15)<<8)|pending_c->data[7];
            const int kd=(pending_c->data[5]<<4)|(pending_c->data[6]>>4);
            if((pending_phase==mit_breakaway::Withdraw || pending_phase==mit_breakaway::Recover) && kd!=164)
              throw std::logic_error("Withdrawal before completed native damping transition");
            if ((pending_phase==mit_breakaway::Withdraw || pending_phase==mit_breakaway::Recover) && ff>applied_ff && first_reduction<0)
              first_reduction=t;
            if ((pending_phase==mit_breakaway::Withdraw || pending_phase==mit_breakaway::Recover) && ff==2048 && first_neutral<0)
              first_neutral=t;
            applied_ff=ff;applied_sequence=pending_sequence;applied_kd=kd;
            motors[1].receive(*pending_c,t);
          }
          pending_c.reset();
          if (sampled) {policy.observe(*sampled);used_feedback=sampled;}
          const auto x=quantized(0),y=quantized(1);
          sampled=mit_breakaway::Sample{t,x.p,y.p,x.v+50./4095.,y.v+50./4095.};
          if (n>=step_at(.018) && !c_off) {
            const auto decision=policy.at(current_sequence++,t);
            pending_phase=decision.phase;pending_sequence=current_sequence;
            commanded_force=decision.force;
            source_kd=decision.damping_code;
            if (decision.phase==mit_breakaway::Stop || decision.phase==mit_breakaway::Failed) pending_stop=true;
            else {
              const int ff=mit_breakaway::Policy::baseline_ff(source_kd)-int(std::floor(commanded_force*4095./20.+.5));
              const Command c{0,0,0,(source_kd+.5)*5/4095.,(ff+.5)*20/4095.-10};
              pending_c=mit_frame(3,c,parameters[1].motor.mapping);
            }
          }
        }
        if (c_off && !a_off && t-c_stop_time>=5.) {motors[0].receive(special_frame(1,0xfd),t);a_off=true;}
        if (a_off && c_off && t-c_stop_time>=10.) break;
      }
      const auto step = surface_research::coupled_step(motors, link, t, end);
      maximum_work_residual = std::max(maximum_work_residual, std::abs(step.work_residual));
      bool newly_failed = false;
      for (int i = 0; i < 2; ++i) {
        const auto &s = motors[i].state();
        max_v[i] = std::max(max_v[i], std::abs(s.velocity));
        max_q[i] = std::max(max_q[i], std::abs(s.position));
        max_tau[i] = std::max(max_tau[i], std::abs(s.motor_torque));
        if (failure_time < 0 && (std::abs(s.velocity) > .1 || std::abs(s.position) > .015 || std::abs(s.motor_torque) > .8)) {
          failure_time = end; failure_axis = i == 0 ? 1 : 3; newly_failed = true;
          if (std::abs(s.velocity) > .1) {reason = "physical_velocity"; failure_value = s.velocity;}
          else if (std::abs(s.position) > .015) {reason = "physical_travel"; failure_value = s.position;}
          else {reason = "physical_torque"; failure_value = s.motor_torque;}
        }
      }
      if (n % (rate / 500) == 0 || newly_failed) {
        const auto &x = motors[0].state(), &y = motors[1].state();
        trace << end << ',' << current_sequence << ',' << x.position << ',' << x.velocity << ',' << x.motor_torque
              << ',' << motors[0].feedback().v << ',' << y.position << ',' << y.velocity << ',' << y.motor_torque
              << ',' << motors[1].feedback().v << ',' << int(motors[0].status()) << ',' << int(motors[1].status())
              << ',' << step.force << ',' << step.work_residual << ',' << int(policy.phase()) << ',' << commanded_force
              << ',' << applied_ff << ',' << applied_sequence << ',' << (used_feedback?used_feedback->time:-1)
              << ',' << (used_feedback?used_feedback->aq:0) << ',' << (used_feedback?used_feedback->cq:0)
              << ',' << applied_kd << ',' << source_kd << '\n';
      }
      if (newly_failed) {
        for (int i = 0; i < 2; ++i) motors[i].receive(special_frame(i == 0 ? 1 : 3, 0xfd), end);
        stopped = a_off = c_off = true; // Ideal immediate model STOP, not a host timing claim.
      }
      if (stopped && end >= failure_time + .25) break;
    }
    trace.close();
    if (!trace) throw std::runtime_error("Trace write failed");
    std::cout << std::setprecision(17) << "{\"completed\":true,\"hardware_IO\":false,\"physical_guard_passed\":"
              << (failure_time < 0 ? "true" : "false") << ",\"failure_time\":" << failure_time
              << ",\"failure_axis\":" << failure_axis << ",\"failure_reason\":\"" << reason
              << "\",\"failure_value\":" << failure_value << ",\"last_sequence\":" << current_sequence
              << ",\"max_velocity\":[" << max_v[0] << ',' << max_v[1] << "],\"max_travel\":[" << max_q[0] << ',' << max_q[1]
              << "],\"max_torque\":[" << max_tau[0] << ',' << max_tau[1] << "],\"max_link_work_residual\":" << maximum_work_residual
              << ",\"a_disabled\":" << (a_off ? "true" : "false") << ",\"c_disabled\":" << (c_off ? "true" : "false")
              << ",\"native_A_D_code\":819,\"native_C_D_code\":164,\"native_C_baseline_ff\":2048,\"C_damping_transition\":true"
              << ",\"withdrawal_time\":" << policy.withdrawal_time()
              << ",\"first_reduction_raw\":" << first_reduction << ",\"first_neutral_raw\":" << first_neutral
              << ",\"model_moving_witness\":" << (policy.witnessed()?"true":"false")
              << ",\"omitted_updates\":" << observed_omissions.size()
              << ",\"policy_phase\":" << int(policy.phase())
              << ",\"actual_moving_withdrawal_proven\":false,\"hardware_admission\":false}\n";
    return failure_time < 0 && policy.witnessed() && policy.phase()==mit_breakaway::Stop ? 0 : 2;
  } catch (const std::exception &e) {std::cerr << e.what() << '\n'; return 1;}
}
