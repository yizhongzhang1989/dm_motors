"""Install model-only mode8 after the mode6/friction-hypothesis fixture."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    (rig/'differential_velocity_damper.hpp').write_bytes(
        Path(__file__).with_name('differential_velocity_damper.hpp').read_bytes())
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp'
    s=replace_once(p.read_text(), 'c["progress_assist_mode"].as<int>()==6)',
        'c["progress_assist_mode"].as<int>()==6 || c["progress_assist_mode"].as<int>()==8)')
    s=replace_once(s, '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);',
        '  if(c["progress_assist_mode"].as<int>()==8) {\n'
        '    require(c["stiffness"].as<double>()==500. &&\n'
        '      c["spring_high_frequency_ratio"].as<double>()==.1 &&\n'
        '      c["spring_transition_time"].as<double>()==.5 &&\n'
        '      c["local_damping"].as<double>()==.4 && c["coupling_damping"].as<double>()==.3 &&\n'
        '      c["zero_start_spring"].as<bool>(),"Unselected differential damping settings");\n'
        '  }\n'
        '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp'
    s='#include "differential_velocity_damper.hpp"\n'+p.read_text()
    s=replace_once(s,'    surface_research::ProgressLoadAssist progress_assist;',
        '    surface_research::DifferentialVelocityDamper differential_damper;\n'
        '    surface_research::ProgressLoadAssist progress_assist;')
    s=replace_once(s,'progress_assist_mode!=4 && progress_assist_mode!=6)',
        'progress_assist_mode!=4 && progress_assist_mode!=6 && progress_assist_mode!=8)')
    s=replace_once(s,'      progress_assist.reset(); history_assist.reset(); resisting_assist.reset();',
        '      progress_assist.reset(); history_assist.reset(); resisting_assist.reset();\n'
        '      differential_damper.reset();')
    s=replace_once(s,'if (progress_assist_mode!=0 && progress_assist_mode!=6) {',
        'if (progress_assist_mode!=0 && progress_assist_mode!=6 && progress_assist_mode!=8) {')
    marker='              if (finite_probe) {\n                // Additional offline admission gate'
    s=replace_once(s,marker,
        '              if (progress_assist_mode==8) {\n'
        '                const auto extra=differential_damper.update(now,filtered[0],filtered[1]);\n'
        '                desired[0].t+=extra[0]; desired[1].t+=extra[1];\n'
        '                result.output=symmetric_targets(desired,control_samples,limits,settings,1,\n'
        '                  ab_ff_probe ? probe_requested : std::array<double,2>{},synchronized);\n'
        '              }\n'+marker)
    p.chmod(0o644);p.write_text(s)
