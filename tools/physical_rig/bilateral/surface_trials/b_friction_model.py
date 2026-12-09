"""Explicit B zero-friction robustness corner; copied model fixture only."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig = Path(source) / 'probe/three_motor_rig'
    p = rig/'ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), 'using t7_cp82d32_26::validate_model;', '''inline void validate_model(const YAML::Node & models,const Selection & s,bool b_zero)
{
  if (!b_zero) {t7_cp82d32_26::validate_model(models,s); return;}
  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_model);
  auto restored=YAML::Clone(models);
  for(const char * key:{"coulomb_friction","viscous_friction","static_friction"}) {
    require(models["motors"]["motor_2"]["parameters"][key].as<double>()==0.,
      "Explicit B zero-friction corner requires all three coefficients zero");
    restored["motors"]["motor_2"]["parameters"][key]=old["motors"]["motor_2"]["parameters"][key];
  }
  t7_cp82d32_26::validate_model(restored,s);
}''')
    s = replace_once(s, '  auto restored=YAML::Clone(c);',
        '  require(c["b_zero_friction"].IsScalar(),"Explicit B friction corner required");\n'
        '  (void)c["b_zero_friction"].as<bool>();\n'
        '  auto restored=YAML::Clone(c); restored.remove("b_zero_friction");')
    p.chmod(0o644)
    p.write_text(s)
    p = rig/'fixture.cpp'
    s = replace_once(p.read_text(),
        'ordinary_k20_c26::validate_model(models, ordinary_c26);',
        'ordinary_k20_c26::validate_model(models, ordinary_c26, c["b_zero_friction"].as<bool>());')
    p.chmod(0o644)
    p.write_text(s)
