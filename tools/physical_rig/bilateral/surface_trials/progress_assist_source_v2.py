"""Install the separately named, bounded progress-assistance research profile."""
from pathlib import Path

from source_priority import replace_once


def install(source):
    root = Path(source)
    profile = root/'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
    text = replace_once(profile.read_text(),
        'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile;}',
        'inline constexpr const char * progress_assist_profile = "surface_progress_assist_v1";\n'
        'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile || p==progress_assist_profile;}')
    profile.chmod(0o644)
    profile.write_text(text)
    (root/'include/dm_motor_bilateral_control/progress_load_assist.hpp').write_bytes(
        Path(__file__).with_name('progress_load_assist.hpp').read_bytes())
    node = root/'src/bilateral_control_node.cpp'
    text = replace_once(node.read_text(),
        '#include "dm_motor_bilateral_control/common_velocity_response.hpp"',
        '#include "dm_motor_bilateral_control/common_velocity_response.hpp"\n'
        '#include "dm_motor_bilateral_control/progress_load_assist.hpp"')
    text = replace_once(text, 'std::array<PeerVelocityFilter, 2> peer_velocity_filters_;',
        'std::array<PeerVelocityFilter, 2> peer_velocity_filters_;\n'
        '  std::array<double, 2> progress_velocity_{};\n'
        '  surface_research::ProgressLoadAssist progress_assist_;')
    text = replace_once(text, 'for (auto & filter : peer_velocity_filters_) {filter.reset();}',
        'for (auto & filter : peer_velocity_filters_) {filter.reset();}\n'
        '    progress_velocity_={}; progress_assist_.reset();')
    text = replace_once(text,
        'control_velocity(i, reference[i].velocity), reference[i].time) : 0;',
        'control_velocity(i, reference[i].velocity), reference[i].time) : 0;\n'
        '        progress_velocity_[i]=reference[i].velocity;')
    gate = '        if ((research_t7_ || research_ordinary_k20_) && !admit_t7_pair()) {return;}'
    prefix = '        output_ = symmetric_targets(desired, latest(), limits_, settings_, recovery_.scale, disturbance,\n          synchronized);\n'
    marker = prefix + gate
    text = replace_once(text, marker,
        prefix + '''        if (research_profile_==ordinary_k20_research::progress_assist_profile) {
          if (!synchronized) {throw std::runtime_error("Progress assistance requires common-time feedback");}
          const double assist=progress_assist_.update(synchronized->time,synchronized->position,
            progress_velocity_[0],progress_velocity_[1],output_.coupling_torque[0],.5);
          for (auto & target : desired) {target.t+=assist;}
          output_=symmetric_targets(desired,latest(),limits_,settings_,recovery_.scale,disturbance,
            synchronized);
        }
''' + gate)
    node.chmod(0o644)
    node.write_text(text)
