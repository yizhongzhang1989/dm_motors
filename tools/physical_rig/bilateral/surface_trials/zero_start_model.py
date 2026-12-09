"""Install the same zero-start reference helper into a copied physical fixture."""
from pathlib import Path
from source_priority import replace_once

def install(source):
 rig=Path(source)/'probe/three_motor_rig'
 (rig/'zero_start_spring.hpp').write_bytes(Path(__file__).with_name('zero_start_spring.hpp').read_bytes())
 p=rig/'ordinary_k20_cp82d32_26_profile.hpp';s=replace_once(p.read_text(),'  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);','  require(c["zero_start_spring"].IsScalar(),"Explicit zero-start boolean required");\n  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);');s=replace_once(s,'  auto restored=YAML::Clone(c);','  auto restored=YAML::Clone(c); restored.remove("zero_start_spring");');p.chmod(0o644);p.write_text(s)
 p=rig/'fixture.cpp';s='#include "zero_start_spring.hpp"\n'+p.read_text();s=replace_once(s,'    SpringResponse spring_response =','    const bool zero_start_selected=c["zero_start_spring"].as<bool>();\n    if(zero_start_selected && progress_assist_mode!=0) {throw std::runtime_error("Zero-start candidate requires assistance off");}\n    SpringResponse spring_response =');s=replace_once(s,'              desired = spring_response.reference(desired, *synchronized, settings);','              desired = zero_start_selected ?\n                surface_research::zero_start_reference(spring_response,desired,*synchronized,settings) :\n                spring_response.reference(desired, *synchronized, settings);');p.chmod(0o644);p.write_text(s)
