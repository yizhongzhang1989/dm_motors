"""Private known-surface transition model; no live controller or geometry edits."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source=Path(source);rig=source/'probe/three_motor_rig'
    (rig/'known_surface_model.hpp').write_bytes(Path(__file__).with_name('known_surface_model.hpp').read_bytes())
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp'
    s='#include "known_surface_model.hpp"\n'+p.read_text()
    s=replace_once(s,'  Selection s; s.contact_input=',
      '  const auto transition=surface_research::KnownSurfaceModel::read(c);\n  Selection s; s.contact_input=')
    # Each pre-existing selector stays unchanged unless the explicit offline
    # environment is selected. Fixed damping/assist/shape restrictions remain.
    assert s.count('s.stiffness==20.')==4
    s=s.replace('s.stiffness==20.','(s.stiffness==20. || transition.enabled)')
    s=replace_once(s,'  auto restored=YAML::Clone(c); restored.remove("known_free_follower_mode");',
      '''  if(transition.enabled) {
    require(range && s.contact_input && c["known_free_follower_mode"].as<int>()==1 &&
      c["tx_residual_mode"].as<int>()==1 && c["native_local_lowpass_damping"].as<bool>() &&
      !c["diagnostic_finite_slave_assist"].as<bool>() &&
      (s.stiffness==20. || s.stiffness==1000.),
      "Transition screen requires endpoint K20/K1000 NOPI+A residual, no other assistance");
  }
  auto restored=YAML::Clone(c); restored.remove("known_surface_transition_model"); restored.remove("known_free_follower_mode");''')
    p.chmod(0o644);p.write_text(s)
    p=source/'include/dm_motor_bilateral_control/bilateral.hpp'
    s=replace_once(p.read_text(),'  bool research_native_lowpass{false};',
      '  bool research_known_surface_transition{false};  // Private offline environment only.\n  bool research_native_lowpass{false};')
    p.chmod(0o644);p.write_text(s)
    p=source/'src/bilateral.cpp'
    s=replace_once(p.read_text(),'    coupling_mode != CouplingMode::Bilateral || stiffness != 20. ||',
      '    coupling_mode != CouplingMode::Bilateral || (stiffness != 20. && !(research_known_surface_transition && stiffness==1000.)) ||')
    s=replace_once(s,'void Settings::validate() const\n{',
      '''void Settings::validate() const
{
  if(research_known_surface_transition && (!research_native_lowpass || !research_overrun_range ||
    (stiffness!=20. && stiffness!=1000.)))
    throw std::invalid_argument("Known-surface transition is fixed offline endpoint ownLP only");''')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s=p.read_text()
    s=replace_once(s,'    const auto ordinary_c26 = ordinary_k20_c26::read_selection(c);',
      '    const auto transition_model=surface_research::KnownSurfaceModel::read(c);\n    const auto ordinary_c26 = ordinary_k20_c26::read_selection(c);')
    s=replace_once(s,'      c["lower_candidate"].as<double>(), c["upper_candidate"].as<double>(), known_free_mode==2);',
      '      transition_model.lower, transition_model.upper, known_free_mode==2);')
    s=replace_once(s,'    settings.research_native_lowpass=native_lowpass;',
      '    settings.research_native_lowpass=native_lowpass;\n    settings.research_known_surface_transition=transition_model.enabled;')
    s=replace_once(s,'    ac_contact::Witness contact_witness;',
      '''    if(transition_model.enabled)contact_face=transition_model.side<0?ac_contact::Face::Lower:ac_contact::Face::Upper;
    ac_contact::Witness contact_witness;''')
    s=replace_once(s,'        wall_force = ordinary_c26.enabled ?',
      '''        wall_force = transition_model.enabled ?
          transition_model.wall(motors[1].state().position,motors[1].state().velocity) : ordinary_c26.enabled ?''')
    s=replace_once(s,'        if ((contact_face == ac_contact::Face::Lower && wall_force.upper_torque != 0.) ||',
      '''        if(transition_model.enabled &&
          std::max(-wall_force.lower_penetration,wall_force.upper_penetration)>.05)
          probe_fail(k,"transition_penetration",1,motors[1].state().position,.05);
        if ((contact_face == ac_contact::Face::Lower && wall_force.upper_torque != 0.) ||''')
    # Old lower-only reverse witness remains diagnostic legacy data. New audit
    # reconstructs both directions from the explicit wall geometry and raw RX.
    anchor='      if (sensitivity.enabled) {\n        summary <<'
    s=replace_once(s,anchor,'''      if(transition_model.enabled) {
        summary << ",\\n  \\"known_surface_transition_model\\": {\\"offline_only\\":true,\\"side\\":"
          << transition_model.side << ",\\"wall_stiffness\\":" << transition_model.stiffness
          << ",\\"lower\\":" << transition_model.lower << ",\\"upper\\":" << transition_model.upper
          << ",\\"initial_clearance\\":0.06,\\"maximum_penetration\\":0.05,\\"hardware_geometry_changed\\":false}";
      }
      if (sensitivity.enabled) {
        summary <<''')
    p.chmod(0o644);p.write_text(s)
