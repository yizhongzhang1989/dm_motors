"""Fixed private mode28: 24ms position-derived peer velocity, assistance off.

Extends the private mode27 source without altering mode27's 80ms helper.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    helper=rig/'position_window_velocity24.hpp';assert not helper.exists()
    helper.write_bytes(Path(__file__).with_name(helper.name).read_bytes())
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp';s=p.read_text()
    token='c["progress_assist_mode"].as<int>()==27)';assert s.count(token)==4
    s=s.replace(token,'c["progress_assist_mode"].as<int>()==27 || c["progress_assist_mode"].as<int>()==28)')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s='#include "position_window_velocity24.hpp"\n'+p.read_text()
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==27;',
        'c["progress_assist_mode"].as<int>()==27 || c["progress_assist_mode"].as<int>()==28;')
    assert s.count('progress_assist_mode!=27)')==2
    s=s.replace('progress_assist_mode!=27)','progress_assist_mode!=27 && progress_assist_mode!=28)')
    s=replace_once(s,'    std::array<surface_research::PositionWindowVelocity, 2> position_velocity;',
        '    std::array<surface_research::PositionWindowVelocity, 2> position_velocity;\n'
        '    std::array<surface_research::PositionWindowVelocity24, 2> position_velocity24;')
    s=replace_once(s,'      for (auto & filter : position_velocity) {filter.reset();}',
        '      for (auto & filter : position_velocity) {filter.reset();}\n'
        '      for (auto & filter : position_velocity24) {filter.reset();}')
    assert s.count('if (progress_assist_mode==27) {')==2
    s=s.replace('if (progress_assist_mode==27) {','if (progress_assist_mode==27 || progress_assist_mode==28) {')
    s=replace_once(s,'              filtered[i] = progress_assist_mode==27 ?',
        '              filtered[i] = progress_assist_mode==28 ?\n'
        '                position_velocity24[i].update(latest[i].position,latest[i].time) :\n'
        '                progress_assist_mode==27 ?')
    token='          << (progress_assist_mode==27 ? ", \\\"peer_position_velocity_window\\\": 0.080" : "")'
    s=replace_once(s,token,token+'\n'
        '          << (progress_assist_mode==28 ? ", \\\"peer_position_velocity_window\\\": 0.024" : "")')
    p.chmod(0o644);p.write_text(s)
