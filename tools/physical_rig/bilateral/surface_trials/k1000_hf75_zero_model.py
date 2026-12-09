"""Bind zero-memory startup into a copied fixed HF75 contact fixture."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig = Path(source)/'probe/three_motor_rig'
    (rig/'zero_start_spring.hpp').write_bytes(
        Path(__file__).with_name('zero_start_spring.hpp').read_bytes())
    p = rig/'ordinary_k20_cp82d32_26_profile.hpp'
    text = replace_once(p.read_text(),
        '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);',
        '''  require(c["zero_start_spring"].IsScalar() && c["zero_start_spring"].as<bool>(),
    "Selected HF75 zero-start fixture requires explicit zero memory");
  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);''')
    text = replace_once(text, '  auto restored=YAML::Clone(c);',
                        '  auto restored=YAML::Clone(c); restored.remove("zero_start_spring");')
    p.chmod(0o644)
    p.write_text(text)
    p = rig/'fixture.cpp'
    text = '#include "zero_start_spring.hpp"\n'+p.read_text()
    text = replace_once(text,
        '              desired = spring_response.reference(desired, *synchronized, settings);',
        '              desired = surface_research::zero_start_reference(\n'
        '                spring_response, desired, *synchronized, settings);')
    # This fixture is already restricted to the named contact input and fixed
    # gains; retain that admission while removing alternate HF screen values.
    text = replace_once(text,
        '(number("spring_high_frequency_ratio", 0.) != .05 && number("spring_high_frequency_ratio", 0.) != .075 && number("spring_high_frequency_ratio", 0.) != .1)',
        'number("spring_high_frequency_ratio", 0.) != .075')
    p.chmod(0o644)
    p.write_text(text)
