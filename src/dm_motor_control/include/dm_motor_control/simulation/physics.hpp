#pragma once

#include <cstdint>
#include <string>

namespace dm_motor::simulation
{
struct PhysicsParameters
{
  double inertia{0.01};
  double viscous_friction{0.02}, coulomb_friction{0.03}, static_friction{0.05};
  // Zero keeps linear viscosity; positive values use b*vs*tanh(v/vs).
  double viscous_saturation_velocity{0};
  std::string friction_model{"coulomb_viscous"};
  double stribeck_velocity{0.15}, friction_negative_scale{1};
  // Optional symmetric LuGre branch: sigma1=0, stiffness=static_friction/scale.
  double friction_displacement_scale{0.001}, initial_bristle_displacement{0};
  double gravity_torque{0}, gravity_offset{0};
  double joint_stiffness{0}, load_torque{0};
  double max_torque{10}, no_load_speed{50}, torque_time_constant{0.002};
  // Physical torque / requested torque, before the physical torque envelope.
  double actuator_gain{1};
  // Motoring torque stays constant up to this speed; zero preserves the legacy envelope.
  double constant_torque_speed{0};
  double lower_limit{-1e6}, upper_limit{1e6};
  double contact_stiffness{200}, contact_damping{2};
  double ambient_temperature{25}, heat_capacity{100}, thermal_resistance{1};
  double winding_resistance{0.8}, torque_constant{1};
  double initial_position{0}, initial_velocity{0};
  void validate() const;
};

// Shared field map for ROS devices, offline fixtures and calibration acquisition.
template<typename Read>
PhysicsParameters read_physics_parameters(Read read, PhysicsParameters p = {})
{
#define PHYSICS(name) p.name = read(#name, p.name)
  PHYSICS(inertia); PHYSICS(viscous_friction); PHYSICS(coulomb_friction);
  PHYSICS(viscous_saturation_velocity);
  PHYSICS(static_friction); PHYSICS(friction_model); PHYSICS(stribeck_velocity);
  PHYSICS(friction_negative_scale); PHYSICS(friction_displacement_scale);
  PHYSICS(initial_bristle_displacement); PHYSICS(gravity_torque); PHYSICS(gravity_offset);
  PHYSICS(joint_stiffness); PHYSICS(load_torque); PHYSICS(max_torque);
  PHYSICS(no_load_speed); PHYSICS(constant_torque_speed); PHYSICS(torque_time_constant);
  PHYSICS(actuator_gain); PHYSICS(lower_limit); PHYSICS(upper_limit);
  PHYSICS(contact_stiffness); PHYSICS(contact_damping); PHYSICS(ambient_temperature);
  PHYSICS(heat_capacity); PHYSICS(thermal_resistance); PHYSICS(winding_resistance);
  PHYSICS(torque_constant); PHYSICS(initial_position); PHYSICS(initial_velocity);
#undef PHYSICS
  return p;
}

struct PhysicsState
{
  double position{0}, velocity{0}, motor_torque{0}, external_torque{0};
  double gravity_torque{0}, friction_torque{0}, contact_torque{0}, net_torque{0};
  double load_torque{0};
  double rotor_temperature{25}, mos_temperature{25}, mechanical_energy{0};
  uint64_t integration_steps{0};
  // LuGre-only storage/work diagnostics; mechanical_energy keeps its old meaning.
  double bristle_displacement{0}, bristle_torque{0}, bristle_energy{0};
  double bristle_drive_work{0}, viscous_dissipation{0}, bristle_dissipation{0};
  double total_storage{0};
};

class JointPhysics
{
public:
  explicit JointPhysics(PhysicsParameters parameters);
  void step(double dt, double requested_torque, double external_torque, bool enabled);
  const PhysicsState & state() const {return state_;}
  const PhysicsParameters & parameters() const {return parameters_;}
private:
  PhysicsParameters parameters_;
  PhysicsState state_;
};
}  // namespace dm_motor::simulation
