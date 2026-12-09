"""Prepare an explicit adjustable profile in a pinned private node source tree.

The historical fixed profile keeps its exact gain restrictions. The new profile
uses the existing K20..1000 contact response schedule and damping domain; its
free-space follower gain remains20. No deployment or hardware motion is done.
"""
from pathlib import Path

from source_priority import replace_once

PROFILE = 'surface_known_free_tunable_v1'


def install(source):
    source = Path(source)
    edits = []

    def edit(relative, old, new):
        path = source / relative
        result = replace_once(path.read_text(), old, new)
        path.chmod(0o644)
        path.write_text(result)
        edits.append(dict(path=relative, old=old, new=new))

    edit('include/dm_motor_bilateral_control/bilateral.hpp',
         'struct Settings\n{',
         'struct Settings\n{\n'
         '  bool research_known_free_tunable{false};  // Explicit prospective profile; hardware qualification separate.\n')
    edit('src/bilateral.cpp', 'void Settings::validate() const\n{',
         'void Settings::validate() const\n{\n'
         '  if (research_known_free_tunable && (!research_native_lowpass || !research_overrun_range))\n'
         '    throw std::invalid_argument("Tunable known-free requires the selected lowpass range");\n')
    edit('src/bilateral.cpp',
         '    coupling_mode != CouplingMode::Bilateral || stiffness != 20. ||\n'
         '    local_damping != .5 || coupling_damping != .25 || !research_margin_064 ||',
         '    coupling_mode != CouplingMode::Bilateral ||\n'
         '    (!research_known_free_tunable && (stiffness != 20. ||\n'
         '      local_damping != .5 || coupling_damping != .25)) || !research_margin_064 ||')
    header = 'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
    edit(header,
         'inline bool own_lowpass_selected(const std::string & p) {return p==own_lowpass_profile;}',
         f'inline constexpr const char * known_free_tunable_profile = "{PROFILE}";\n'
         'inline bool own_lowpass_selected(const std::string & p) {return p==own_lowpass_profile || p==known_free_tunable_profile;}')
    edit(header, '  settings.validate();\n',
         '  settings.validate();\n'
         '  if(settings.research_known_free_tunable != (profile==known_free_tunable_profile))\n'
         '    throw std::invalid_argument("Tunable known-free flag/profile mismatch");\n')
    node = 'src/bilateral_control_node.cpp'
    edit(node,
         '    settings_.research_native_lowpass=ordinary_k20_research::own_lowpass_selected(research_profile_);',
         '    settings_.research_known_free_tunable=(research_profile_==ordinary_k20_research::known_free_tunable_profile);\n'
         '    settings_.research_native_lowpass=ordinary_k20_research::own_lowpass_selected(research_profile_);')
    edit(node,
         '    if(known_free_enabled_) {\n'
         '      if(!settings_.research_native_lowpass || !research_ordinary_k20_ ||\n'
         '         settings_.stiffness!=20. || settings_.local_damping!=.5 ||\n'
         '         settings_.coupling_damping!=.25 || rate_!=500.)',
         '    if(settings_.research_known_free_tunable && !known_free_enabled_)\n'
         '      throw std::invalid_argument("Tunable known-free profile requires its known surface feature");\n'
         '    if(known_free_enabled_) {\n'
         '      if(!settings_.research_native_lowpass || !research_ordinary_k20_ ||\n'
         '         (!settings_.research_known_free_tunable &&\n'
         '          (settings_.stiffness!=20. || settings_.local_damping!=.5 ||\n'
         '           settings_.coupling_damping!=.25)) || rate_!=500.)')
    edit(node,
         '    if(known_free_enabled_) state.message += "; known_free_NOPI_v1";',
         '    if(known_free_enabled_) state.message += settings_.research_known_free_tunable ?\n'
         '      "; known_free_tunable_NOPI_v1 free_K=20" : "; known_free_NOPI_v1";')
    return dict(profile=PROFILE, edits=edits, hardware_admission=False,
                fixed_free_follower_gain=20.,
                candidate_contact_K_domain=[20., 1000.],
                candidate_local_damping_domain=[.25, 1.5],
                candidate_coupling_damping_domain=[0., .35],
                domains_physically_qualified=False,
                original_target_generation_and_guards_unchanged=True)
