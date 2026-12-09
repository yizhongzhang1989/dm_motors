#pragma once

#include "dm_motor_control/simulation/physics.hpp"
#include "dm_motor_control/simulation/feedback.hpp"
#include <dm_motor_control/runtime.hpp>

#include <deque>
#include <map>
#include <random>
#include <string>
#include <vector>

namespace dm_motor::simulation
{
struct DeviceParameters
{
  dm_motor::MotorConfig motor;
  PhysicsParameters physics;
  double integration_step{0.0005}, bus_voltage{48};
  // Optional internal velocity-estimator lag for robustness experiments; zero is ideal.
  double velocity_time_constant{0}, velocity_delay{0};
  // Reporting dynamics never change the physical state or internal servo feedback.
  std::string feedback_velocity_source{"internal"};
  double feedback_velocity_time_constant{0}, feedback_velocity_delay{0};
  double feedback_torque_time_constant{0}, feedback_torque_delay{0};
  // Sensor effects are independent of MIT packet quantization. Zero preserves
  // the ideal encoder; one sampled value serves both native PD and all queries.
  double encoder_resolution{0}, encoder_noise_stddev{0}, encoder_sample_period{0};
  int64_t encoder_noise_seed{1};
  // Transport scheduling belongs to the node/fixture, not the physical motor.
  double command_delay{0}, feedback_delay{0};
  double velocity_kp{1}, velocity_ki{0}, position_kp{8}, position_ki{0};
  double anchor_stiffness{0.5};
  std::string persistence_file;
};

struct SpringAnchor
{
  bool active{false};
  double position{0}, bearing{0};
  uint64_t revision{0};
};

class VirtualMotor
{
public:
  explicit VirtualMotor(DeviceParameters parameters, double time = 0);
  void advance(double time);
  std::vector<dm_motor::Frame> receive(const dm_motor::Frame & frame, double time);
  void external_torque(double torque, double valid_for, double time);
  void external_spring(double position, double stiffness, double damping,
    double valid_for, double time);
  void set_anchor(double bearing);
  void clear_anchor();
  const SpringAnchor & anchor() const {return anchor_;}
  double anchor_torque() const;
  double transient_torque() const {return external_remaining() > 0 ? external_ : 0;}
  void inject_fault(uint8_t status);
  void set_voltage(double voltage);
  void power_cycle();
  uint32_t register_value(uint8_t rid) const;
  dm_motor::Feedback feedback() const;
  const PhysicsState & state() const {return physics_.state();}
  const DeviceParameters & parameters() const {return parameters_;}
  double encoder_position() const {return encoder_sample_ - zero_offset_;}
  double external_remaining() const {return std::max(0.0, external_deadline_ - time_);}
  double voltage() const {return voltage_;}
  double time() const {return time_;}
  uint8_t status() const {return status_;}
  uint64_t commands() const {return commands_;}
private:
  double commanded_torque(double dt);
  uint8_t physical_fault() const;
  dm_motor::Frame feedback_packet() const;
  void save();
  void restore_registers();
  void sample_encoder(double time);
  DeviceParameters parameters_;
  JointPhysics physics_;
  FeedbackDynamics feedback_dynamics_;
  dm_motor::Target target_;
  std::map<uint8_t, uint32_t> registers_, saved_;
  double time_, last_command_, zero_offset_{0}, saved_offset_{0};
  double encoder_sample_{0}, next_encoder_sample_{0};
  std::mt19937 encoder_random_;
  std::normal_distribution<double> encoder_noise_{0, 1};
  double external_{0}, external_deadline_{0}, voltage_;
  double spring_position_{0}, spring_stiffness_{0}, spring_damping_{0};
  bool spring_{false};
  SpringAnchor anchor_;
  double velocity_integral_{0}, position_integral_{0};
  uint8_t status_{0}, injected_fault_{0};
  uint64_t commands_{0};
};
}  // namespace dm_motor::simulation
