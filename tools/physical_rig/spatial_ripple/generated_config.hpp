#pragma once
#include "core.hpp"
namespace spatial_ripple {
inline constexpr char frozen_config_sha256[] = "153e56e56394c1fa55fb4283fbb5eb736c2edbed719c890cd57233f31987f350";
inline constexpr char base_plan_sha256[] = "5fa35b019d473a3fb2c09bec538cb057861eee0c6719810f28f3e2b1db9bd90a";
inline bool frozen_config_matches(const Config &c) {
  return
    c.alpha == 0.25 &&
    c.design_velocity == -0.29 &&
    c.lead_seconds == 0.0023 &&
    c.phase_anchor == -311.1932146965627 &&
    c.quantum == 0.004884004884004884 &&
    c.cap_codes == 6 &&
    c.feedback_age_limit == 0.01 &&
    c.step_gap_limit == 0.006 &&
    c.taper_start == 0.8 &&
    c.full_start == 2.05 &&
    c.full_end == 8.05 &&
    c.taper_end == 9.3 &&
    c.neutral_start == 10.05 &&
    c.duration == 15.1 &&
    c.components[0].order == 720 &&
    c.components[0].beta_real == 0.00017585805072899488 &&
    c.components[0].beta_imag == -0.00026408429291870095 &&
    c.components[0].h_real == -0.003711941775949408 &&
    c.components[0].h_imag == -0.007542326230616087 &&
    c.components[1].order == 840 &&
    c.components[1].beta_real == -0.0002637285068230067 &&
    c.components[1].beta_imag == -6.0009261928468255e-05 &&
    c.components[1].h_real == -0.010129606272420493 &&
    c.components[1].h_imag == -0.0048384724457705905 &&
    c.components[2].order == 960 &&
    c.components[2].beta_real == 3.0796423540938034e-05 &&
    c.components[2].beta_imag == 0.00027138722380521015 &&
    c.components[2].h_real == -0.008693922777134943 &&
    c.components[2].h_imag == 0.0009530646951103149;
}
} // namespace spatial_ripple
