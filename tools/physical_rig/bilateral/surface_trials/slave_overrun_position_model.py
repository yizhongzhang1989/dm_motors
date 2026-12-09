"""Experimental model overlay on the frozen HF50 .5/.1 brake source.

No ROS node, deployment or hardware admission. Default false preserves the old
law. The model caller passes the raw common-time error saved before shaping;
enabled callers that omit it fail rather than silently using shaped error.
"""
from pathlib import Path
import shutil
from source_priority import replace_once


def install(source):
    source = Path(source)
    inc = source / 'include/dm_motor_bilateral_control'
    helper = inc / 'slave_overrun_position_gate.hpp'
    assert not helper.exists()
    inc.chmod(0o755)
    shutil.copy2(Path(__file__).with_name(helper.name), helper)

    def save(p, s):
        p.chmod(0o644)
        p.write_text(s)

    p = inc / 'bilateral.hpp'
    s = replace_once(p.read_text(), '  bool research_slave_overrun_brake{false};',
                    '  bool research_slave_overrun_brake{false};\n'
                    '  bool research_slave_overrun_position_gate{false};')
    s = replace_once(s, 'const std::optional<CommonTimePositions> & spring_positions = std::nullopt);',
                    'const std::optional<CommonTimePositions> & spring_positions = std::nullopt,\n'
                    '  const std::optional<double> & raw_common_error = std::nullopt);')
    save(p, s)

    p = source / 'src/bilateral.cpp'
    s = replace_once(p.read_text(), '#include <algorithm>',
                    '#include <algorithm>\n#include "dm_motor_bilateral_control/slave_overrun_position_gate.hpp"')
    signature = 'const std::optional<CommonTimePositions> & spring_positions)'
    assert s.count(signature) == 2  # private differential and public symmetric
    s = s.replace(signature, signature[:-1] + ',\n  const std::optional<double> & raw_common_error)')
    s = replace_once(s, 'recovery_scale, disturbance, spring_positions);',
                    'recovery_scale, disturbance, spring_positions, raw_common_error);')
    s = replace_once(s, '  Output out;\n  if (settings.research_slave_overrun_brake)',
                    '  double brake_scale = 1.;\n'
                    '  if (settings.research_slave_overrun_position_gate) {\n'
                    '    if (!settings.research_slave_overrun_brake || !raw_common_error || !spring_positions)\n'
                    '    {throw std::invalid_argument("Position gate requires explicit unshaped common error and common positions");}\n'
                    '    for (size_t i=0;i<2;++i) {limits[i].validate();finite_sample(latest[i]);}\n'
                    '    brake_scale += slave_overrun_position_gate(*raw_common_error,\n'
                    '      latest[1].velocity+limits[1].direction*limits[1].mapping.v/4095.,\n'
                    '      settings.direction,2*std::max(limits[0].mapping.p,limits[1].mapping.p)/65535.);\n'
                    '  }\n  Output out;\n  if (settings.research_slave_overrun_brake)')
    s = replace_once(s, 'out.slave_overrun_brake_torque=recovery_scale*slave_overrun_brake(',
                    'out.slave_overrun_brake_torque=recovery_scale*brake_scale*slave_overrun_brake(')
    s = replace_once(s, 'out.raw_torque[i]+=slave_overrun_brake(',
                    'out.raw_torque[i]+=brake_scale*slave_overrun_brake(')
    s = replace_once(s, 'void Settings::validate() const\n{',
                    'void Settings::validate() const\n{\n'
                    '  if (research_slave_overrun_position_gate && (!research_overrun_range || !research_slave_overrun_brake))\n'
                    '  {throw std::invalid_argument("Position gate requires the selected range and original B brake");}')
    save(p, s)

    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), '  if (c["slave_overrun_brake"] && !range) {',
                    '  if (c["slave_overrun_position_gate"]) {\n'
                    '    require(range && c["slave_overrun_brake"] && c["slave_overrun_brake"].as<bool>() &&\n'
                    '      c["slave_overrun_position_gate"].IsScalar() && c["slave_overrun_position_gate"].as<bool>(),\n'
                    '      "Position gate requires explicit true on the original HF50 range brake");\n'
                    '  }\n  if (c["slave_overrun_brake"] && !range) {')
    s = replace_once(s, 'restored.remove("slave_overrun_brake");',
                    'restored.remove("slave_overrun_brake"); restored.remove("slave_overrun_position_gate");')
    save(p, s)

    p = source / 'probe/three_motor_rig/fixture.cpp'
    token = '    settings.research_slave_overrun_brake=c["slave_overrun_brake"] ? c["slave_overrun_brake"].as<bool>() : false;'
    s = replace_once(p.read_text(), token, token + '\n'
                    '    settings.research_slave_overrun_position_gate=c["slave_overrun_position_gate"] ? c["slave_overrun_position_gate"].as<bool>() : false;')
    # spring_raw is calculated from synchronized positions before zero_start_reference.
    s = replace_once(s, 'ab_ff_probe ? probe_requested : std::array<double, 2>{}, synchronized);',
                    'ab_ff_probe ? probe_requested : std::array<double, 2>{}, synchronized, spring_raw);')
    token = '          << ", \\\"native_P_request\\\": 0, \\\"native_D_request\\\": " << native_gains(settings).kd'
    s = replace_once(s, token,
                    '          << (settings.research_slave_overrun_position_gate ? ", \\\"slave_overrun_position_gate\\\": true, \\\"gate_begin_position_bins\\\": 1, \\\"gate_full_position_bins\\\": 2, \\\"gate_max_extra_brake_Nm\\\": 0.1" : "")\n' + token)
    save(p, s)
