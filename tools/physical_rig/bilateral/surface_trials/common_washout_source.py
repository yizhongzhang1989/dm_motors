"""Isolated zero-start research profile with bounded common fluctuation damping."""
from pathlib import Path
from source_priority import replace_once
def install(source):
    root=Path(source)
    p=root/'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
    s=replace_once(p.read_text(),
      'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile || p==zero_start_profile;}',
      'inline constexpr const char * washout_profile = "surface_common_washout_v1";\n'
      'inline bool zero_memory_selected(const std::string & p) {return p==zero_start_profile || p==washout_profile;}\n'
      'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile || zero_memory_selected(p);}')
    p.chmod(0o644);p.write_text(s)
    (root/'include/dm_motor_bilateral_control/common_washout_damper.hpp').write_bytes(Path(__file__).with_name('common_washout_damper.hpp').read_bytes())
    p=root/'src/bilateral_control_node.cpp';s=p.read_text()
    s=replace_once(s,'#include "dm_motor_bilateral_control/zero_start_spring.hpp"',
      '#include "dm_motor_bilateral_control/zero_start_spring.hpp"\n#include "dm_motor_bilateral_control/common_washout_damper.hpp"')
    old='research_profile_==ordinary_k20_research::zero_start_profile';assert s.count(old)==2
    s=s.replace(old,'ordinary_k20_research::zero_memory_selected(research_profile_)')
    s=replace_once(s,'    if (common_velocity_response_) {common_velocity_response_->reset();}',
      '    if (common_velocity_response_) {common_velocity_response_->reset();}\n    common_washout_.reset();')
    s=replace_once(s,'  std::optional<CommonVelocityResponse> common_velocity_response_;',
      '  std::optional<CommonVelocityResponse> common_velocity_response_;\n  surface_research::CommonWashoutDamper common_washout_;')
    marker='''        output_ = symmetric_targets(desired, latest(), limits_, settings_, recovery_.scale, disturbance,
          synchronized);
        if ((research_t7_ || research_ordinary_k20_) && !admit_t7_pair()) {return;}'''
    replacement='''        output_ = symmetric_targets(desired, latest(), limits_, settings_, recovery_.scale, disturbance,
          synchronized);
        if (research_profile_==ordinary_k20_research::washout_profile) {
          const auto extra=common_washout_.update(time,
            control_velocity(0,latest_[0]->velocity),control_velocity(1,latest_[1]->velocity));
          desired[0].t+=extra[0];desired[1].t+=extra[1];
          output_=symmetric_targets(desired,latest(),limits_,settings_,recovery_.scale,
            disturbance,synchronized);
        }
        if ((research_t7_ || research_ordinary_k20_) && !admit_t7_pair()) {return;}'''
    s=replace_once(s,marker,replacement)
    p.chmod(0o644);p.write_text(s)
