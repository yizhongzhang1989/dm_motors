// Offline production-device counterexample for compact-P anchoring at many turns.
// Diagnostic only. No ROS, bus access, firmware claims or hardware admission.
#include <dm_motor_control/simulation/model.hpp>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

int main(int argc, char **argv)
{
  if (argc != 2) throw std::invalid_argument("Require pinned model parameters");
  const auto models=YAML::LoadFile(argv[1]);
  std::cout << std::setprecision(17) << "{\"cases\":[";
  for (int scenario=0; scenario<2; ++scenario) {
    auto p=dm_motor::simulation::device_parameters(
      dm_motor::simulation::motor_model_values(models,"motor_2"));
    p.motor.id=2; p.motor.master=0; p.motor.mode=dm_motor::Mode::Mit;
    p.integration_step=1./32000.; p.persistence_file.clear();
    p.physics.initial_position=scenario ? -334.4278832026184 : 0.;
    p.physics.initial_velocity=0.; p.physics.lower_limit=-1000.;p.physics.upper_limit=1000.;
    dm_motor::simulation::VirtualMotor device(p);
    const double position=scenario ? -9.422064545662623 : 0.;
    const auto frame=dm_motor::mit_frame(2,{position,0.,(82.+.5)*500./4095.,
      (491.+.5)*5./4095.,0.},p.motor.mapping);
    const auto command=dm_motor::decode_mit(frame,p.motor.mapping);
    device.receive(dm_motor::special_frame(2,0xfc),0.);
    device.receive(frame,0.);
    double peak_torque=0.,peak_speed=0.,peak_travel=0.;
    for (int tick=0;tick<=640;++tick) {
      const double now=tick/32000.;
      if (tick) device.advance(now);
      if (tick==320) device.receive(dm_motor::special_frame(2,0xfd),now);
      peak_torque=std::max(peak_torque,std::abs(device.state().motor_torque));
      peak_speed=std::max(peak_speed,std::abs(device.state().velocity));
      peak_travel=std::max(peak_travel,std::abs(device.state().position-p.physics.initial_position));
    }
    if ((!scenario && peak_torque>=.05) || (scenario && peak_torque<=.8) || device.status()!=0)
      throw std::runtime_error("Expected domain counterexample or disabled termination missing");
    if (scenario) std::cout << ',';
    std::cout << "{\"initial_motor_position\":" << p.physics.initial_position
      << ",\"decoded_target_position\":" << command.p
      << ",\"initial_unsaturated_PD\":" << command.kp*(command.p-p.physics.initial_position)+command.kd*command.v+command.t
      << ",\"peak_model_motor_torque\":" << peak_torque << ",\"peak_model_speed\":" << peak_speed
      << ",\"peak_model_displacement\":" << peak_travel << ",\"disabled\":true}";
  }
  std::cout << "],\"scope\":\"20ms offline production-device counterexample,FD at10ms; no actual timeline fit or firmware-internal measurement\"}\n";
}
