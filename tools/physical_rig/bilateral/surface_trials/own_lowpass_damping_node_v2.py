"""Install the fixed K20 low-pass diagnostic in a private node snapshot.

No installed package, driver, runtime parameter or hardware state is changed.
The caller supplies and pins the tested model and the frozen HF50 parent.
"""
from pathlib import Path
import shutil

from source_priority import replace_once


PROFILE = 'surface_k20_own_lowpass_damping_v1'


def install(source, model):
    source, model = Path(source), Path(model)
    copied = [
        'src/bilateral.cpp',
        'include/dm_motor_bilateral_control/bilateral.hpp',
    ]
    for relative in copied:
        target = source / relative
        target.chmod(0o644)
        shutil.copy2(model / relative, target)
    helper = 'include/dm_motor_bilateral_control/own_lowpass_damping_reference.hpp'
    shutil.copy2(model / 'probe/three_motor_rig/own_lowpass_damping_reference.hpp', source / helper)
    edits = []

    def edit(relative, old, new):
        path = source / relative
        updated = replace_once(path.read_text(), old, new)
        path.chmod(0o644)
        path.write_text(updated)
        edits.append(dict(path=relative, old=old, new=new))

    header = 'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
    edit(header,
         'inline bool overrun_range_selected(const std::string & p) {return p==overrun_range::profile;}',
         f'inline constexpr const char * own_lowpass_profile = "{PROFILE}";\n'
         'inline bool own_lowpass_selected(const std::string & p) {return p==own_lowpass_profile;}\n'
         'inline bool overrun_range_selected(const std::string & p) {return p==overrun_range::profile || own_lowpass_selected(p);}')
    edit(header, '  settings.validate();\n',
         '  settings.validate();\n'
         '  if(settings.research_native_lowpass!=own_lowpass_selected(profile))\n'
         '    throw std::invalid_argument("Own lowpass flag requires its fixed K20 profile");\n')
    edit(header, 'native_gains(settings).kd != (tunable ? 2.*D+B : 1.)',
         'native_gains(settings).kd != (tunable ? 2.*D+B-(own_lowpass_selected(profile) ? .2 : 0.) : 1.)')

    node = 'src/bilateral_control_node.cpp'
    edit(node, '#include "dm_motor_bilateral_control/ordinary_k20_research_profile.hpp"',
         '#include "dm_motor_bilateral_control/ordinary_k20_research_profile.hpp"\n'
         '#include "dm_motor_bilateral_control/own_lowpass_damping_reference.hpp"')
    edit(node, '    settings_.research_overrun_range=',
         '    settings_.research_native_lowpass=ordinary_k20_research::own_lowpass_selected(research_profile_);\n'
         '    settings_.research_overrun_range=')
    edit(node, '    if (spring_response_) {spring_response_->reset();}\n',
         '    if (spring_response_) {spring_response_->reset();}\n'
         '    for (auto & filter : own_lowpass_reference_) {filter.reset();}\n')
    edit(node, '        const auto synchronized = spring_positions(time);\n'
         '        if (synchronized) {common_time = synchronized->time;}',
         '        if (settings_.research_native_lowpass) {\n'
         '          for (size_t i = 0; i < axes_.size(); ++i) {\n'
         '            desired[i].t += own_lowpass_reference_[i].update(\n'
         '              latest_[i]->time, control_velocity(i, latest_[i]->velocity));\n'
         '          }\n'
         '        }\n'
         '        const auto synchronized = spring_positions(time);\n'
         '        if (synchronized) {common_time = synchronized->time;}')
    edit(node, '    state.controller_source = client_;',
         '    if (settings_.research_native_lowpass) {\n'
         '      state.message += "; own_velocity_lowpass_tau=0.030 local_reference_gain=-0.2";\n'
         '    }\n'
         '    state.controller_source = client_;')
    edit(node, '  std::optional<SpringResponse> spring_response_;',
         '  std::array<surface_research::OwnLowpassDampingReference, 2> own_lowpass_reference_;\n'
         '  std::optional<SpringResponse> spring_response_;')
    return dict(copied=copied, helper=helper, edits=edits, profile=PROFILE)
