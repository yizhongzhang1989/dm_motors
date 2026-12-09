"""Model-only signed-load ablation after history_assist_model.install."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig = Path(source) / 'probe/three_motor_rig'
    (rig/'resisting_load_assist.hpp').write_bytes(
        Path(__file__).with_name('resisting_load_assist.hpp').read_bytes())
    p = rig/'ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), 'c["progress_assist_mode"].as<int>()<=3',
                     'c["progress_assist_mode"].as<int>()<=4')
    p.chmod(0o644)
    p.write_text(s)
    p = rig/'fixture.cpp'
    s = '#include "resisting_load_assist.hpp"\n' + p.read_text()
    s = replace_once(s, '    surface_research::HistoryLoadAssist history_assist;',
                     '    surface_research::HistoryLoadAssist history_assist;\n'
                     '    surface_research::ResistingLoadAssist resisting_assist;')
    s = replace_once(s, 'progress_assist.reset(); history_assist.reset();',
                     'progress_assist.reset(); history_assist.reset(); resisting_assist.reset();')
    s = replace_once(s, 'progress_assist_mode!=0 && progress_assist_mode!=3)',
                     'progress_assist_mode!=0 && progress_assist_mode!=3 && progress_assist_mode!=4)')
    s = replace_once(s, 'const double assist=progress_assist_mode==3 ?',
                     'const double assist=progress_assist_mode==4 ?\n'
                     '                  resisting_assist.update(synchronized->time,synchronized->position,\n'
                     '                    result.output.coupling_torque[0],.5) :\n'
                     '                  progress_assist_mode==3 ?')
    p.chmod(0o644)
    p.write_text(s)
