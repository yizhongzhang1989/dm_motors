"""Install the isolated zero-start profile; no original profile math changes."""
from pathlib import Path
from source_priority import replace_once

def install(source):
 root=Path(source);p=root/'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
 s=replace_once(p.read_text(),'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile;}',
  'inline constexpr const char * zero_start_profile = "surface_zero_start_v1";\ninline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile || p==zero_start_profile;}');p.chmod(0o644);p.write_text(s)
 (root/'include/dm_motor_bilateral_control/zero_start_spring.hpp').write_bytes(Path(__file__).with_name('zero_start_spring.hpp').read_bytes())
 p=root/'src/bilateral_control_node.cpp';s=p.read_text();s=replace_once(s,'#include "dm_motor_bilateral_control/common_velocity_response.hpp"','#include "dm_motor_bilateral_control/common_velocity_response.hpp"\n#include "dm_motor_bilateral_control/zero_start_spring.hpp"')
 a='''        if (spring_response_ && spring_response_->enabled()) {
          if (!synchronized) {throw std::runtime_error("Spring response requires common-time feedback");}
          desired = spring_response_->reference(desired, *synchronized, settings_);
        }'''
 b='''        if (spring_response_ && (spring_response_->enabled() ||
          research_profile_==ordinary_k20_research::zero_start_profile)) {
          if (!synchronized) {throw std::runtime_error("Spring response requires common-time feedback");}
          desired = research_profile_==ordinary_k20_research::zero_start_profile ?
            surface_research::zero_start_reference(*spring_response_,desired,*synchronized,settings_) :
            spring_response_->reference(desired, *synchronized, settings_);
        }'''
 s=replace_once(s,a,b);p.chmod(0o644);p.write_text(s)
