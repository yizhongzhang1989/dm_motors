"""Install the bounded common-assistance candidate in a copied research node."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    root = Path(source)
    p = root/'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
    s = replace_once(p.read_text(),
        'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile;}',
        'inline constexpr const char * common_assist_profile = "surface_common_assist_v1";\n'
        'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile || p==common_assist_profile;}')
    p.chmod(0o644); p.write_text(s)
    (root/'include/dm_motor_bilateral_control/common_load_assist.hpp').write_bytes(
        Path(__file__).with_name('common_load_assist.hpp').read_bytes())
    p = root/'src/bilateral_control_node.cpp'; s = p.read_text()
    s = replace_once(s, '#include "dm_motor_bilateral_control/common_velocity_response.hpp"',
        '#include "dm_motor_bilateral_control/common_velocity_response.hpp"\n'
        '#include "dm_motor_bilateral_control/common_load_assist.hpp"')
    s = replace_once(s, 'std::array<PeerVelocityFilter, 2> peer_velocity_filters_;',
        'std::array<PeerVelocityFilter, 2> peer_velocity_filters_;\n'
        '  std::array<double, 2> assist_velocity_{};')
    s = replace_once(s, 'for (auto & filter : peer_velocity_filters_) {filter.reset();}',
        'for (auto & filter : peer_velocity_filters_) {filter.reset();}\n'
        '    assist_velocity_={};')
    s = replace_once(s,
        'control_velocity(i, reference[i].velocity), reference[i].time) : 0;',
        'control_velocity(i, reference[i].velocity), reference[i].time) : 0;\n'
        '        assist_velocity_[i]=reference[i].velocity;')
    token = '''        output_ = symmetric_targets(desired, latest(), limits_, settings_, recovery_.scale, disturbance,
          synchronized);
        if ((research_t7_ || research_ordinary_k20_) && !admit_t7_pair()) {return;}'''
    replacement = '''        output_ = symmetric_targets(desired, latest(), limits_, settings_, recovery_.scale, disturbance,
          synchronized);
        if (research_profile_==ordinary_k20_research::common_assist_profile) {
          const double assist=surface_research::common_load_assist(output_.coupling_torque[0],
            assist_velocity_[0],assist_velocity_[1],.5);
          for (auto & target : desired) {target.t+=assist;}
          output_=symmetric_targets(desired,latest(),limits_,settings_,recovery_.scale,disturbance,
            synchronized);
        }
        if ((research_t7_ || research_ordinary_k20_) && !admit_t7_pair()) {return;}'''
    s = replace_once(s, token, replacement)
    p.chmod(0o644); p.write_text(s)
