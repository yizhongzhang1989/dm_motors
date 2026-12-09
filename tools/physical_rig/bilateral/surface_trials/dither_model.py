"""Install B-only mode5 in a copied fixture, after resisting_assist_model."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig = Path(source) / 'probe/three_motor_rig'
    (rig/'motion_dither.hpp').write_bytes(Path(__file__).with_name('motion_dither.hpp').read_bytes())
    p = rig/'ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), 'c["progress_assist_mode"].as<int>()<=4',
                     'c["progress_assist_mode"].as<int>()<=5')
    p.chmod(0o644)
    p.write_text(s)
    p = rig/'fixture.cpp'
    s = '#include "motion_dither.hpp"\n' + p.read_text()
    s = replace_once(s, '    surface_research::ResistingLoadAssist resisting_assist;',
                     '    surface_research::ResistingLoadAssist resisting_assist;\n'
                     '    surface_research::MotionDither motion_dither;')
    s = replace_once(s, 'history_assist.reset(); resisting_assist.reset();',
                     'history_assist.reset(); resisting_assist.reset(); motion_dither.reset();')
    s = replace_once(s, 'progress_assist_mode!=3 && progress_assist_mode!=4)',
                     'progress_assist_mode!=3 && progress_assist_mode!=4 && progress_assist_mode!=5)')
    s = replace_once(s, 'if (progress_assist_mode!=0) {',
                     'if (progress_assist_mode!=0 && progress_assist_mode!=5) {')
    marker = '              if (finite_probe) {\n                // Additional offline admission gate'
    s = replace_once(s, marker,
        '              if (progress_assist_mode==5) {\n'
        '                desired[1].t+=motion_dither.update(synchronized->time,synchronized->position[0]);\n'
        '                result.output=symmetric_targets(desired,control_samples,limits,settings,1,\n'
        '                  ab_ff_probe ? probe_requested : std::array<double,2>{},synchronized);\n'
        '              }\n' + marker)
    p.chmod(0o644)
    p.write_text(s)
