"""Model-only mode9: same bounded damper, bypass the existing8ms host filter."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp'
    s=replace_once(p.read_text(),'c["progress_assist_mode"].as<int>()==6 || c["progress_assist_mode"].as<int>()==8)',
        'c["progress_assist_mode"].as<int>()==6 || c["progress_assist_mode"].as<int>()==8 || c["progress_assist_mode"].as<int>()==9)')
    s=replace_once(s,'  if(c["progress_assist_mode"].as<int>()==8) {',
        '  if(c["progress_assist_mode"].as<int>()==8 || c["progress_assist_mode"].as<int>()==9) {')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s=p.read_text()
    s=replace_once(s,'if(zero_start_selected && progress_assist_mode!=0 && progress_assist_mode!=3 && progress_assist_mode!=4 && progress_assist_mode!=6 && progress_assist_mode!=8)',
        'if(zero_start_selected && progress_assist_mode!=0 && progress_assist_mode!=3 && progress_assist_mode!=4 && progress_assist_mode!=6 && progress_assist_mode!=8 && progress_assist_mode!=9)')
    s=replace_once(s,'if (progress_assist_mode!=0 && progress_assist_mode!=6 && progress_assist_mode!=8) {',
        'if (progress_assist_mode!=0 && progress_assist_mode!=6 && progress_assist_mode!=8 && progress_assist_mode!=9) {')
    s=replace_once(s,'              if (progress_assist_mode==8) {\n'
        '                const auto extra=differential_damper.update(now,filtered[0],filtered[1]);',
        '              if (progress_assist_mode==8 || progress_assist_mode==9) {\n'
        '                const double va=progress_assist_mode==8 ? filtered[0] :\n'
        '                  std::clamp(latest[0].velocity+limits[0].mapping.v/4095.,\n'
        '                    -limits[0].mapping.v,limits[0].mapping.v);\n'
        '                const double vb=progress_assist_mode==8 ? filtered[1] :\n'
        '                  std::clamp(latest[1].velocity+limits[1].mapping.v/4095.,\n'
        '                    -limits[1].mapping.v,limits[1].mapping.v);\n'
        '                const auto extra=differential_damper.update(now,va,vb);')
    p.chmod(0o644);p.write_text(s)
