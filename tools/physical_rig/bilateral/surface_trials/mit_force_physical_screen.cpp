// Offline only: actual native command codec + existing device/physics equations.
// A conditional prior screen, not a reconstruction or firmware calibration.
#include "dm_motor_control/simulation/model.hpp"
#include "onset_coupled_step.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

using namespace dm_motor;
using namespace dm_motor::simulation;

int main(int argc, char **argv) {
  try {
    if (argc != 8) throw std::invalid_argument("models plan trace friction phase subdivision dynamics");
    const auto document = YAML::LoadFile(argv[1]);
    const std::string friction = argv[4], dynamics = argv[7];
    const int phase = std::stoi(argv[5]), subdivision = std::stoi(argv[6]);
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
    std::ifstream input(argv[2]);
    std::vector<Frame> forces;
    int sequence; Command command;
    while (input >> sequence >> command.p >> command.v >> command.kp >> command.kd >> command.t) {
      if (sequence != int(forces.size()) + 1 || command.kp != 0 || command.kd != 5)
        throw std::invalid_argument("Unexpected force input sequence");
      forces.push_back(mit_frame(3, command, parameters[1].motor.mapping));
    }
    if (forces.size() != 93) throw std::invalid_argument("Exactly93 force inputs required");
    Frame a; a.id = 1; a.data = {0x7f, 0xff, 0x7f, 0xf0, 0, 0x99, 0x98, 0x07};
    const auto decoded = decode_mit(a, parameters[0].motor.mapping);
    if (decoded.kp != 0 || decoded.kd != 3) throw std::logic_error("A damping differs");
    std::ofstream trace(argv[3]);
    trace << std::setprecision(17)
          << "time,sequence,a_q,a_v,a_tau,a_report_v,c_q,c_v,c_tau,c_report_v,a_status,c_status,link_force,work_residual\n";
    double max_v[2]{}, max_q[2]{}, max_tau[2]{}, maximum_work_residual = 0;
    double failure_time = -1, failure_value = 0;
    int failure_axis = 0; std::string reason;
    bool stopped = false, a_off = false, c_off = false;
    int current_sequence = 0;
    const int rate = 32000 * subdivision;
    const auto step_at = [rate](double t) {return std::llround(t * rate);};
    for (long long n = 0; n < step_at(10.956); ++n) {
      const double t = double(n) / rate, end = double(n + 1) / rate;
      if (!stopped) {
        if (n == 0) {
          motors[0].receive(mit_frame(1, {}, parameters[0].motor.mapping), t);
          motors[0].receive(special_frame(1, 0xfc), t);
        }
        if (n >= step_at(.006) && n < step_at(5.952) && (n - step_at(.006)) % (rate / 500) == 0)
          motors[0].receive(a, t);
        if (n == step_at(.012)) {
          motors[1].receive(mit_frame(3, {}, parameters[1].motor.mapping), t);
          motors[1].receive(special_frame(3, 0xfc), t);
        }
        if (n >= step_at(.018) && n < step_at(.952) && (n - step_at(.018)) % (rate / 500) == 0) {
          current_sequence = std::min(93, int((n - step_at(.017)) / (rate / 100)) + 1);
          motors[1].receive(forces[current_sequence - 1], t);
        }
        if (n == step_at(.952)) {motors[1].receive(special_frame(3, 0xfd), t); c_off = true;}
        if (n == step_at(5.952)) {motors[0].receive(special_frame(1, 0xfd), t); a_off = true;}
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
              << ',' << step.force << ',' << step.work_residual << '\n';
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
              << ",\"actual_moving_withdrawal_proven\":false,\"hardware_admission\":false}\n";
    return failure_time < 0 ? 0 : 2;
  } catch (const std::exception &e) {std::cerr << e.what() << '\n'; return 1;}
}
