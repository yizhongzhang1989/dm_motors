"""Install the fixed-gain common assistance in a copied offline rig fixture."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    root = Path(source) / 'probe/three_motor_rig'
    (root / 'common_load_assist.hpp').write_bytes(
        Path(__file__).with_name('common_load_assist.hpp').read_bytes())
    p = root / 'ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(),
        '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);',
        '  require(c["common_load_assist_gain"].as<double>()==.5,"Only selected common assist gain");\n'
        '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);')
    s = replace_once(s, '  auto restored=YAML::Clone(c);',
        '  auto restored=YAML::Clone(c); restored.remove("common_load_assist_gain");')
    p.chmod(0o644); p.write_text(s)
    p = root / 'fixture.cpp'
    s = '#include "common_load_assist.hpp"\n' + p.read_text()
    marker = '              if (finite_probe) {\n                // Additional offline admission gate'
    s = replace_once(s, marker,
        '              const double assist=surface_research::common_load_assist(\n'
        '                result.output.coupling_torque[0],filtered[0],filtered[1],.5);\n'
        '              for (auto & target : desired) {target.t+=assist;}\n'
        '              result.output=symmetric_targets(desired,control_samples,limits,settings,1,\n'
        '                ab_ff_probe ? probe_requested : std::array<double,2>{},synchronized);\n'
        + marker)
    p.chmod(0o644); p.write_text(s)
