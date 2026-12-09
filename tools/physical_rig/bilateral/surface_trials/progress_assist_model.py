"""Install a three-way, model-only assistance comparison in a copied fixture."""
from pathlib import Path

from source_priority import replace_once


def install(source):
    rig = Path(source) / 'probe/three_motor_rig'
    for name in ('common_load_assist.hpp', 'progress_load_assist.hpp'):
        (rig/name).write_bytes(Path(__file__).with_name(name).read_bytes())
    profile = rig/'ordinary_k20_cp82d32_26_profile.hpp'
    text = replace_once(profile.read_text(),
        '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);',
        '  require(c["progress_assist_mode"].as<int>()>=0 && '
        'c["progress_assist_mode"].as<int>()<=2,"Unselected assistance mode");\n'
        '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);')
    text = replace_once(text, '  auto restored=YAML::Clone(c);',
        '  auto restored=YAML::Clone(c); restored.remove("progress_assist_mode");')
    profile.chmod(0o644)
    profile.write_text(text)
    fixture = rig/'fixture.cpp'
    text = '#include "common_load_assist.hpp"\n#include "progress_load_assist.hpp"\n' + fixture.read_text()
    text = replace_once(text, '    SpringResponse spring_response =',
        '    surface_research::ProgressLoadAssist progress_assist;\n'
        '    const int progress_assist_mode=c["progress_assist_mode"].as<int>();\n'
        '    SpringResponse spring_response =')
    text = replace_once(text,
        '      spring_response.reset();  // Production STOP retires internal spring state.',
        '      spring_response.reset();  // Production STOP retires internal spring state.\n'
        '      progress_assist.reset();')
    marker = '              if (finite_probe) {\n                // Additional offline admission gate'
    text = replace_once(text, marker,
        '              if (progress_assist_mode!=0) {\n'
        '                const double assist=progress_assist_mode==1 ?\n'
        '                  surface_research::common_load_assist(result.output.coupling_torque[0],\n'
        '                    filtered[0],filtered[1],.5) :\n'
        '                  progress_assist.update(synchronized->time,synchronized->position,\n'
        '                    filtered[0],filtered[1],result.output.coupling_torque[0],.5);\n'
        '                for (auto & target : desired) {target.t+=assist;}\n'
        '                result.output=symmetric_targets(desired,control_samples,limits,settings,1,\n'
        '                  ab_ff_probe ? probe_requested : std::array<double,2>{},synchronized);\n'
        '              }\n' + marker)
    fixture.chmod(0o644)
    fixture.write_text(text)
