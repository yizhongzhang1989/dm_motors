#pragma once
#include "ac_contact_scenario.hpp"
#include <yaml-cpp/yaml.h>

namespace surface_research {
// Explicit offline environment change. Never a replacement hardware geometry.
struct KnownSurfaceModel {
  bool enabled{};
  int side{};
  double stiffness{},lower=ac_contact::lower,upper=ac_contact::upper;

  static KnownSurfaceModel read(const YAML::Node& c) {
    KnownSurfaceModel s;
    const auto tag=c["known_surface_transition_model"];
    if(!tag)return s;
    if(!tag.IsMap() || tag.size()!=4 ||
       tag["name"].as<std::string>()!="offline_known_surface_transition_v1" ||
       tag["initial_clearance"].as<double>()!=.06)
      throw std::invalid_argument("Exact offline transition model selector required");
    s.enabled=true;s.side=tag["side"].as<int>();s.stiffness=tag["wall_stiffness"].as<double>();
    const double origin=c["initial_position_b"].as<double>();
    if((s.side!=-1 && s.side!=1) || (s.stiffness!=200. && s.stiffness!=20000.) ||
       !std::isfinite(origin) || origin-ac_contact::lower<=.35 || ac_contact::upper-origin<=.35)
      throw std::invalid_argument("Transition requires selected face/material and original safe anchor");
    if(s.side<0)s.lower=origin-.06;else s.upper=origin+.06;
    return s;
  }

  ac_contact::Wall wall(double q,double v)const {
    if(!enabled || !std::isfinite(q) || !std::isfinite(v))
      throw std::invalid_argument("Selected finite transition wall state required");
    ac_contact::Wall r;
    const double kl=side<0?stiffness:200.,ku=side>0?stiffness:200.;
    r.lower_penetration=std::min(q-lower,0.);
    r.upper_penetration=std::max(q-upper,0.);
    if(r.lower_penetration<0.)r.lower_torque=std::max(0.,-kl*r.lower_penetration-2.*v);
    if(r.upper_penetration>0.)r.upper_torque=std::min(0.,-ku*r.upper_penetration-2.*v);
    r.energy=.5*kl*r.lower_penetration*r.lower_penetration+
      .5*ku*r.upper_penetration*r.upper_penetration;
    return r;
  }
};
} // namespace surface_research
