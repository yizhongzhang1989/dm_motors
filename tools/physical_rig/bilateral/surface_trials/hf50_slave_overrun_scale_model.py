"""HF50 range adaptation of the frozen133 whole-B-brake multiplier.

Only the existing profile conditional insertion anchor differs from133;
all four source changes otherwise retain the same multiplier implementation.

Install only on the already frozen .5/.1 overrun source. Default scale1 keeps
that law; scale2 doubles both coefficient and cap before all existing budgets.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source = Path(source)
    p = source / 'include/dm_motor_bilateral_control/bilateral.hpp'
    s = replace_once(p.read_text(), '  bool research_slave_overrun_brake{false};',
                     '  bool research_slave_overrun_brake{false};\n'
                     '  double research_slave_overrun_scale{1.};')
    p.chmod(0o644); p.write_text(s)
    p = source / 'src/bilateral.cpp'
    s = replace_once(p.read_text(), 'void Settings::validate() const\n{',
                     'void Settings::validate() const\n{\n'
                     '  if ((research_slave_overrun_scale != 1. && research_slave_overrun_scale != 2.) ||\n'
                     '    (!research_slave_overrun_brake && research_slave_overrun_scale != 1.))\n'
                     '  {throw std::invalid_argument("Only fixed brake scale1 or enabled scale2 admitted");}')
    s = replace_once(s, 'out.slave_overrun_brake_torque=recovery_scale*slave_overrun_brake(',
                     'out.slave_overrun_brake_torque=recovery_scale*settings.research_slave_overrun_scale*slave_overrun_brake(')
    s = replace_once(s, 'out.raw_torque[i]+=slave_overrun_brake(',
                     'out.raw_torque[i]+=settings.research_slave_overrun_scale*slave_overrun_brake(')
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), '  if (c["slave_overrun_brake"] && !range) {',
                     '  if (c["slave_overrun_scale"]) {\n'
                     '    require(c["slave_overrun_brake"] && c["slave_overrun_brake"].as<bool>() &&\n'
                     '      c["slave_overrun_scale"].IsScalar() && c["slave_overrun_scale"].as<double>()==2.,\n'
                     '      "Only selected doubled overrun-brake comparison admitted");\n'
                     '  }\n  if (c["slave_overrun_brake"] && !range) {')
    s = replace_once(s, 'restored.remove("slave_overrun_brake");',
                     'restored.remove("slave_overrun_brake"); restored.remove("slave_overrun_scale");')
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/fixture.cpp'
    token = '    settings.research_slave_overrun_brake=c["slave_overrun_brake"] ? c["slave_overrun_brake"].as<bool>() : false;'
    s = replace_once(p.read_text(), token, token+'\n'
                     '    settings.research_slave_overrun_scale=c["slave_overrun_scale"] ? c["slave_overrun_scale"].as<double>() : 1.;')
    old = '          << (settings.research_slave_overrun_brake ? ", \\\"slave_overrun_brake\\\": true, \\\"brake_coefficient\\\": 0.5, \\\"brake_cap\\\": 0.1, \\\"brake_deadband_codes\\\": 1" : "")'
    new = '          << (settings.research_slave_overrun_brake ? (settings.research_slave_overrun_scale==2. ?\n'
    new += '            ", \\\"slave_overrun_brake\\\": true, \\\"brake_coefficient\\\": 1.0, \\\"brake_cap\\\": 0.2, \\\"brake_deadband_codes\\\": 1, \\\"slave_overrun_scale\\\": 2" :\n'
    new += '            ", \\\"slave_overrun_brake\\\": true, \\\"brake_coefficient\\\": 0.5, \\\"brake_cap\\\": 0.1, \\\"brake_deadband_codes\\\": 1") : "")'
    s = replace_once(s, old, new)
    p.chmod(0o644); p.write_text(s)
