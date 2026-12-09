"""Install an isolated B-only spring-force assist profile after zero_start_source."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    root=Path(source)
    p=root/'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
    s=replace_once(p.read_text(),
        'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile || p==zero_start_profile;}',
        'inline constexpr const char * slave_profile = "surface_slave_spring_v1";\n'
        'inline bool zero_memory_selected(const std::string & p) {return p==zero_start_profile || p==slave_profile;}\n'
        'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile || zero_memory_selected(p);}')
    p.chmod(0o644);p.write_text(s)
    (root/'include/dm_motor_bilateral_control/slave_spring_assist.hpp').write_bytes(
        Path(__file__).with_name('slave_spring_assist.hpp').read_bytes())
    p=root/'src/bilateral_control_node.cpp'
    s=replace_once(p.read_text(),
        '#include "dm_motor_bilateral_control/zero_start_spring.hpp"',
        '#include "dm_motor_bilateral_control/zero_start_spring.hpp"\n'
        '#include "dm_motor_bilateral_control/slave_spring_assist.hpp"')
    old='research_profile_==ordinary_k20_research::zero_start_profile'
    assert s.count(old)==2
    s=s.replace(old,'ordinary_k20_research::zero_memory_selected(research_profile_)')
    marker='''        output_ = symmetric_targets(desired, latest(), limits_, settings_, recovery_.scale, disturbance,
          synchronized);
        if ((research_t7_ || research_ordinary_k20_) && !admit_t7_pair()) {return;}'''
    replacement='''        output_ = symmetric_targets(desired, latest(), limits_, settings_, recovery_.scale, disturbance,
          synchronized);
        if (research_profile_==ordinary_k20_research::slave_profile) {
          const auto extra=surface_research::slave_spring_assist(output_.coupling_torque[1]);
          desired[1].t+=extra[1];
          output_=symmetric_targets(desired,latest(),limits_,settings_,recovery_.scale,
            disturbance,synchronized);
        }
        if ((research_t7_ || research_ordinary_k20_) && !admit_t7_pair()) {return;}'''
    s=replace_once(s,marker,replacement)
    p.chmod(0o644);p.write_text(s)
