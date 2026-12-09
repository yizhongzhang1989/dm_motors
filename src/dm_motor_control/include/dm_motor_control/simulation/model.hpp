#pragma once

#include "dm_motor_control/simulation/device.hpp"
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace dm_motor::simulation
{
// One field map for the ROS device and offline fixtures. Topology (ID, mode,
// namespace) belongs to the caller, never to an identified physical model.
template<typename Read>
DeviceParameters read_device_parameters(Read read, DeviceParameters p = {})
{
#define FIELD(name, member) p.member = read(name, p.member)
  FIELD("mapping_position", motor.mapping.p);
  FIELD("mapping_velocity", motor.mapping.v);
  FIELD("mapping_torque", motor.mapping.t);
  p.physics = read_physics_parameters(read, p.physics);
#define DEVICE(name) FIELD(#name, name)
  DEVICE(integration_step); DEVICE(bus_voltage); DEVICE(velocity_time_constant); DEVICE(velocity_delay);
  DEVICE(feedback_velocity_source); DEVICE(feedback_velocity_time_constant);
  DEVICE(feedback_velocity_delay); DEVICE(feedback_torque_time_constant);
  DEVICE(feedback_torque_delay); DEVICE(velocity_kp); DEVICE(velocity_ki);
  DEVICE(position_kp); DEVICE(position_ki); DEVICE(anchor_stiffness); DEVICE(persistence_file);
  DEVICE(encoder_resolution); DEVICE(encoder_noise_stddev); DEVICE(encoder_sample_period);
  DEVICE(encoder_noise_seed); DEVICE(command_delay); DEVICE(feedback_delay);
#undef DEVICE
#undef FIELD
  return p;
}

inline std::set<std::string> model_parameter_names()
{
  std::set<std::string> names{"physics_rate", "state_rate"};
  read_device_parameters([&](const char * name, auto value) {names.insert(name); return value;});
  return names;
}

inline void validate_model_mapping(const YAML::Node & node)
{
  if (!node.IsMap()) {throw std::invalid_argument("Model parameters must be a mapping");}
  const auto names = model_parameter_names();
  std::set<std::string> seen;
  for (const auto & item : node) {
    const auto key = item.first.as<std::string>();
    if (!seen.insert(key).second || !names.count(key) || !item.second.IsScalar()) {
      throw std::invalid_argument("Unknown, duplicate or nonscalar model parameter: " + key);
    }
  }
}

// Evidence is kept with the model and never interpreted as an additional gain.
// A measured claim must identify both its source and the parameters it covers.
inline void validate_model_evidence(const YAML::Node & evidence)
{
  if (!evidence || !evidence.IsMap()) {
    throw std::invalid_argument("Versioned models require an evidence mapping");
  }
  for (const auto & item : evidence) {
    const auto entry = item.second;
    const auto status = entry["status"].as<std::string>();
    if ((status != "measured" && status != "assumed" && status != "unidentified") ||
      !entry["parameters"].IsSequence() || entry["parameters"].size() == 0 ||
      !entry["source"].IsScalar() || entry["source"].as<std::string>().empty())
    {
      throw std::invalid_argument("Invalid model evidence: " + item.first.as<std::string>());
    }
  }
}

inline bool has_motor_model(const YAML::Node & document, const std::string & key)
{
  return document["schema_version"] ? static_cast<bool>(document["motors"][key]) :
    static_cast<bool>(document[key]);
}

inline YAML::Node motor_model_values(const YAML::Node & document, const std::string & key)
{
  if (!document.IsMap() || !has_motor_model(document, key)) {
    throw std::invalid_argument("Missing simulation model: " + key);
  }
  if (!document["schema_version"]) {
    // Historical offline snapshots contain topology and metadata too. Keep them
    // reproducible, while only mapping supported physical/device fields.
    if (!document[key].IsMap()) {throw std::invalid_argument("Invalid legacy motor model");}
    return YAML::Clone(document[key]);
  }
  if (document["schema_version"].as<int>() != 1) {
    throw std::invalid_argument("Unsupported measured motor model schema_version");
  }
  const auto defaults = document["defaults"];
  const auto motor = document["motors"][key];
  validate_model_mapping(defaults["parameters"]);
  validate_model_mapping(motor["parameters"]);
  validate_model_evidence(defaults["evidence"]);
  validate_model_evidence(motor["evidence"]);
  auto values = YAML::Clone(defaults["parameters"]);
  for (const auto & item : motor["parameters"]) {
    values[item.first.as<std::string>()] = YAML::Clone(item.second);
  }
  return values;
}

inline DeviceParameters device_parameters(const YAML::Node & values, DeviceParameters p = {})
{
  return read_device_parameters([&](const char * name, auto fallback) {
      using T = decltype(fallback);
      if (!values[name]) {return fallback;}
      const T value = values[name].as<T>();
      if constexpr (std::is_floating_point_v<T>) {
        if (!std::isfinite(value)) {throw std::invalid_argument(std::string("Nonfinite model parameter: ") + name);}
      }
      return value;
    }, p);
}
}  // namespace dm_motor::simulation
