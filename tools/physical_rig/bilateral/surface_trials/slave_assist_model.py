"""Model-only mode6 after resisting_assist_model, without the dither adapter."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig = Path(source) / 'probe/three_motor_rig'
    (rig/'slave_spring_assist.hpp').write_bytes(
        Path(__file__).with_name('slave_spring_assist.hpp').read_bytes())
    p = rig/'ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), 'c["progress_assist_mode"].as<int>()<=4',
                     '(c["progress_assist_mode"].as<int>()<=4 || '
                     'c["progress_assist_mode"].as<int>()==6)')
    p.chmod(0o644)
    p.write_text(s)
    p = rig/'fixture.cpp'
    s = '#include "slave_spring_assist.hpp"\n' + p.read_text()
    s = replace_once(s, 'progress_assist_mode!=3 && progress_assist_mode!=4)',
                     'progress_assist_mode!=3 && progress_assist_mode!=4 && progress_assist_mode!=6)')
    s = replace_once(s, 'if (progress_assist_mode!=0) {',
                     'if (progress_assist_mode!=0 && progress_assist_mode!=6) {')
    marker = '              if (finite_probe) {\n                // Additional offline admission gate'
    s = replace_once(s, marker,
        '              if (progress_assist_mode==6) {\n'
        '                const auto boost=surface_research::slave_spring_assist(result.output.coupling_torque[1]);\n'
        '                desired[1].t+=boost[1];\n'
        '                result.output=symmetric_targets(desired,control_samples,limits,settings,1,\n'
        '                  ab_ff_probe ? probe_requested : std::array<double,2>{},synchronized);\n'
        '              }\n' + marker)
    p.chmod(0o644)
    p.write_text(s)
