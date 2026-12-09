"""Explicit B friction hypotheses in copied model fixtures only."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig = Path(source) / 'probe/three_motor_rig'
    p = rig/'ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), 'using t7_cp82d32_26::validate_model;', '''inline void validate_model(const YAML::Node & models,const Selection & s,const std::string & hypothesis)
{
  require(hypothesis=="old" || hypothesis=="Fc128-Fs160" || hypothesis=="Fc128-Fs180",
    "Unselected B friction hypothesis");
  if (hypothesis=="old") {t7_cp82d32_26::validate_model(models,s); return;}
  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_model);
  auto restored=YAML::Clone(models);
  const auto bp=models["motors"]["motor_2"]["parameters"];
  require(bp["coulomb_friction"].as<double>()==.128 &&
    bp["static_friction"].as<double>()==(hypothesis=="Fc128-Fs160" ? .16 : .18),
    "B friction coefficients differ from explicit hypothesis");
  for(const char * key:{"coulomb_friction","static_friction"}) {
    restored["motors"]["motor_2"]["parameters"][key]=old["motors"]["motor_2"]["parameters"][key];
  }
  t7_cp82d32_26::validate_model(restored,s);
}''')
    s = replace_once(s, '  auto restored=YAML::Clone(c);',
        '  require(c["b_friction_hypothesis"].IsScalar(),"Explicit B friction hypothesis required");\n'
        '  auto restored=YAML::Clone(c); restored.remove("b_friction_hypothesis");')
    p.chmod(0o644)
    p.write_text(s)
    p = rig/'fixture.cpp'
    s = replace_once(p.read_text(),
        'ordinary_k20_c26::validate_model(models, ordinary_c26);',
        'ordinary_k20_c26::validate_model(models, ordinary_c26, c["b_friction_hypothesis"].as<std::string>());')
    p.chmod(0o644)
    p.write_text(s)
