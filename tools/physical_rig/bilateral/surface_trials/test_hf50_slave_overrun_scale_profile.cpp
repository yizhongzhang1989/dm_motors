#include "ac_contact_scenario.hpp"
#include "ordinary_k20_cp82d32_26_profile.hpp"
#include <cassert>
#include <iostream>
#include <limits>

using namespace dm_motor_bilateral_control;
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
  assert(ordinary_k20_c26::read_selection(original).enabled);
  auto selected = YAML::Clone(original);
  selected["research_profile"] = overrun_range::profile;
  unsigned accepted = 0;
  for (double k : {20.,20.25,35.,50.,75.,100.,200.,300.,500.,750.,999.5,1000.}) {
    for (double b : {.25,.5,1.5}) for (double d : {0.,.25,.35}) for (double scale : {1.,2.}) {
      auto c = YAML::Clone(selected);
      if (scale==2.) c["slave_overrun_scale"] = scale;
      c["stiffness"] = k; c["local_damping"] = b; c["coupling_damping"] = d;
      c["spring_high_frequency_ratio"] = overrun_range::high(k)/k;
      c["spring_transition_time"] = overrun_range::tau(k);
      auto s = ordinary_k20_c26::read_selection(c);
      assert(s.enabled && s.contact_input && s.stiffness == k); ++accepted;
    }
  }
  for (const auto & key : {"stiffness", "local_damping", "coupling_damping",
    "spring_high_frequency_ratio", "spring_transition_time"}) {
    auto c = YAML::Clone(selected); c[key] = std::numeric_limits<double>::quiet_NaN();
    rejects([&] {ordinary_k20_c26::read_selection(c);});
  }
  for (double k : {19.99,1000.01}) {
    auto c = YAML::Clone(selected); c["stiffness"] = k;
    rejects([&] {ordinary_k20_c26::read_selection(c);});
  }
  for (double b : {.249,1.501}) {
    auto c = YAML::Clone(selected); c["local_damping"] = b;
    rejects([&] {ordinary_k20_c26::read_selection(c);});
  }
  for (double d : {-.001,.351}) {
    auto c = YAML::Clone(selected); c["coupling_damping"] = d;
    rejects([&] {ordinary_k20_c26::read_selection(c);});
  }
  for (const auto & key : {"slave_overrun_brake", "zero_start_spring"}) {
    auto c = YAML::Clone(selected); c[key] = false;
    rejects([&] {ordinary_k20_c26::read_selection(c);});
    c.remove(key); rejects([&] {ordinary_k20_c26::read_selection(c);});
  }
  for (const auto & key : {"spring_high_frequency_ratio", "spring_transition_time",
    "initial_position_a", "initial_position_b", "initial_position_c", "lower_candidate",
    "upper_candidate", "command_delay", "feedback_delay", "duration"}) {
    auto c = YAML::Clone(selected); c[key] = c[key].as<double>() + .001;
    rejects([&] {ordinary_k20_c26::read_selection(c);});
  }
  {auto c = YAML::Clone(selected); c["research_profile"] = "typo";
    rejects([&] {ordinary_k20_c26::read_selection(c);});}
  for (const auto & key : {"slave_overrun_scale", "pair_relative_brake", "unknown_option"}) {
    auto c = YAML::Clone(selected); c[key] = 1;
    rejects([&] {ordinary_k20_c26::read_selection(c);});
  }
  for(double bad : {-1.,0.,1.,1.5,3.,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    auto c=YAML::Clone(selected);c["slave_overrun_scale"]=bad;
    rejects([&] {ordinary_k20_c26::read_selection(c);});
  }
  {auto c=YAML::Clone(selected);c["slave_overrun_scale"]=2.;c["slave_overrun_brake"]=false;
    rejects([&] {ordinary_k20_c26::read_selection(c);});}
  {auto c = YAML::Clone(original); c["stiffness"] = 500.;
    rejects([&] {ordinary_k20_c26::read_selection(c);});}
  std::cout << accepted << " range profile combinations, " << rejected << " rejected mutations\n";
}
