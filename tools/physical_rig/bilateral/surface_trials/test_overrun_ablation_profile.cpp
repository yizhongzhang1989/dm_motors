#include "ac_contact_scenario.hpp"
#include "ordinary_k20_cp82d32_26_profile.hpp"
#include <cassert>
#include <iostream>

unsigned rejected = 0;
template<class F> void rejects(F f)
{
  bool bad = false;
  try {f();} catch (const std::exception &) {bad = true;}
  assert(bad); ++rejected;
}

int main(int argc, char ** argv)
{
  assert(argc == 2);
  const auto original = YAML::LoadFile(argv[1]);
  assert(ordinary_k20_c26::read_selection(original).stiffness == 1000.);
  auto selected = YAML::Clone(original); selected["diagnostic_no_brake"] = true;
  assert(ordinary_k20_c26::read_selection(selected).stiffness == 1000.);
  for (const auto & key : {"diagnostic_no_brake", "slave_overrun_brake", "zero_start_spring"}) {
    auto c = YAML::Clone(selected); c[key] = false;
    rejects([&] {ordinary_k20_c26::read_selection(c);});
  }
  for (const auto & key : {"stiffness", "local_damping", "coupling_damping",
    "spring_high_frequency_ratio", "spring_transition_time", "initial_position_a",
    "initial_position_b", "initial_position_c", "command_delay", "feedback_delay", "duration"}) {
    auto c = YAML::Clone(selected);
    c[key] = key == std::string("local_damping") ? 1.501 : key == std::string("coupling_damping") ? .351 : c[key].as<double>()+.001;
    rejects([&] {ordinary_k20_c26::read_selection(c);});
  }
  {auto c = YAML::Clone(selected); c["research_profile"] = "offline_unloaded_K200_HF35_45_55_v1";
    rejects([&] {ordinary_k20_c26::read_selection(c);});}
  {auto c = YAML::Clone(selected); c["diagnostic_no_brake"] = "invalid";
    rejects([&] {ordinary_k20_c26::read_selection(c);});}
  {auto c = YAML::Clone(selected); c["diagnostic_no_brake"] = YAML::Node(YAML::NodeType::Map);
    rejects([&] {ordinary_k20_c26::read_selection(c);});}
  for (const auto & key : {"slave_overrun_scale", "pair_relative_brake", "unknown_option"}) {
    auto c = YAML::Clone(selected); c[key] = 1;
    rejects([&] {ordinary_k20_c26::read_selection(c);});
  }
  std::cout << "2 exact selected profiles and " << rejected << " rejected mutations\n";
}
