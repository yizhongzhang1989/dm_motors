"""One explicitly tagged model-only removal of the phase134 B brake.

Keep all core, spring and helper bytes unchanged. The fixture still validates
the entire selected range case, then turns off only the optional brake flags.
This diagnostic is neither a controller profile nor a hardware admission.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source = Path(source)
    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), '  Selection s; s.contact_input=',
                    '  if (c["diagnostic_no_brake"]) {\n'
                    '    require(range && c["diagnostic_no_brake"].IsScalar() &&\n'
                    '      c["diagnostic_no_brake"].as<bool>(),"Explicit range-only brake ablation required");\n'
                    '  }\n  Selection s; s.contact_input=')
    s = replace_once(s, '  auto restored=YAML::Clone(c);',
                    '  auto restored=YAML::Clone(c); restored.remove("diagnostic_no_brake");')
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/fixture.cpp'
    s = replace_once(p.read_text(), '    const auto selected_shape=overrun_range_selected ?',
                    '    const bool diagnostic_no_brake=c["diagnostic_no_brake"] && c["diagnostic_no_brake"].as<bool>();\n'
                    '    const auto selected_shape=overrun_range_selected ?')
    s = replace_once(s, '    settings.research_overrun_range=overrun_range_selected;',
                    '    settings.research_overrun_range=overrun_range_selected && !diagnostic_no_brake;')
    s = replace_once(s, '    settings.research_slave_overrun_brake=c["slave_overrun_brake"] ? c["slave_overrun_brake"].as<bool>() : false;',
                    '    settings.research_slave_overrun_brake=!diagnostic_no_brake && (c["slave_overrun_brake"] ? c["slave_overrun_brake"].as<bool>() : false);')
    s = replace_once(s, '          << (settings.research_overrun_range ? ',
                    '          << (diagnostic_no_brake ? ", \\\"diagnostic_no_brake\\\": true, \\\"slave_overrun_brake\\\": false" : "")\n'
                    '          << (overrun_range_selected ? ')
    p.chmod(0o644); p.write_text(s)
