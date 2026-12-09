"""Bind the tunable zero-start profile into a copied contact model fixture.

Uses byte-identical controller core/headers from the candidate node snapshot.
Only the selected K/B/D/shape admission changes; physical/motion/stop guards
and the zero-start helper remain. No model or hardware execution is selected.
"""
from pathlib import Path
from source_priority import replace_once


def install(source, node_source):
    root=Path(source);node=Path(node_source);rig=root/'probe/three_motor_rig'
    for relative in ['src/bilateral.cpp',
                     'include/dm_motor_bilateral_control/bilateral.hpp',
                     'include/dm_motor_bilateral_control/spring_response.hpp']:
        p=root/relative;p.chmod(0o644);p.write_bytes((node/relative).read_bytes())
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp'
    text=replace_once(p.read_text(),
        '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);',
        '''  require(c["research_profile"].IsScalar() &&
    c["research_profile"].as<std::string>()=="surface_hf75_zero_tunable_v1",
    "Explicit tunable zero-start profile required");
  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);''')
    text=replace_once(text,
        'auto restored=YAML::Clone(c); restored.remove("zero_start_spring");',
        'auto restored=YAML::Clone(c); restored.remove("zero_start_spring"); restored.remove("research_profile");')
    text=replace_once(text,
        's.direction==1 && (s.stiffness>=20.',
        's.research_margin_064 && s.direction==1 && (s.stiffness>=20.')
    p.chmod(0o644);p.write_text(text)
    p=rig/'fixture.cpp'
    old='''    if (!ordinary_c26.contact_input || number("stiffness", 0.) != 1000. ||
      number("spring_high_frequency_ratio", 0.) != .075 ||
      number("local_damping", 0.) != .5 || number("coupling_damping", 0.) != .25 || number("spring_transition_time", 0.) != 1.5)
      throw std::invalid_argument("K1000 offline HF screen requires HF50/75/100 at T1.5/B.5/D.25");'''
    new='''    const auto selected_shape=SpringResponse::selected_surface_range(number("stiffness",0.));
    if (!ordinary_c26.contact_input ||
      number("spring_high_frequency_ratio",0.)!=selected_shape.ratio() ||
      number("spring_transition_time",0.)!=selected_shape.transition_time())
      throw std::invalid_argument("Tunable zero-start contact requires exact selected K20..1000 shape");'''
    text=replace_once(p.read_text(),old,new)
    text=replace_once(text,'    Settings settings;',
                     '    Settings settings; settings.research_margin_064=ordinary_c26.enabled;')
    text=replace_once(text,
        'ordinary_c26.enabled ? SpringResponse(number("spring_high_frequency_ratio",1.),number("spring_transition_time",.5),0.,.02,false)',
        'ordinary_c26.enabled ? SpringResponse::selected_surface_range(settings.stiffness)')
    p.chmod(0o644);p.write_text(text)
