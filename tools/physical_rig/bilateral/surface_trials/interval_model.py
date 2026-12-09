"""Install the fixed two-position-bin spring memory hypothesis in a copied rig."""
from pathlib import Path
from interval_memory_source import install as install_spring
from source_priority import replace_once


def install(source):
    install_spring(source)
    root = Path(source) / 'probe/three_motor_rig'
    p = root / 'ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(),
        '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);',
        '  require(c["spring_memory_bins"].as<int>()==2,"Only selected two-bin memory interval");\n'
        '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);')
    s = replace_once(s, '  auto restored=YAML::Clone(c);',
        '  auto restored=YAML::Clone(c); restored.remove("spring_memory_bins");')
    p.chmod(0o644); p.write_text(s)
    p = root / 'fixture.cpp'
    s = replace_once(p.read_text(), '    CommonVelocityResponse common_velocity_response(',
        '    spring_response.select_interval_memory(50./65535.);\n'
        '    CommonVelocityResponse common_velocity_response(')
    p.chmod(0o644); p.write_text(s)
