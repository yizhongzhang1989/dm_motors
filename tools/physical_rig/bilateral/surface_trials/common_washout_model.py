"""Install one fixed mode13 common washout contrast on mode12 fixture."""
from pathlib import Path
from source_priority import replace_once
def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    (rig/'common_washout_damper.hpp').write_bytes(Path(__file__).with_name('common_washout_damper.hpp').read_bytes())
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp';s=p.read_text()
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==6 || c["progress_assist_mode"].as<int>()==8 || c["progress_assist_mode"].as<int>()==9 || c["progress_assist_mode"].as<int>()==11 || c["progress_assist_mode"].as<int>()==12)',
      'c["progress_assist_mode"].as<int>()==6 || c["progress_assist_mode"].as<int>()==8 || c["progress_assist_mode"].as<int>()==9 || c["progress_assist_mode"].as<int>()==11 || c["progress_assist_mode"].as<int>()==12 || c["progress_assist_mode"].as<int>()==13)')
    s=replace_once(s,'  if(c["progress_assist_mode"].as<int>()==8 || c["progress_assist_mode"].as<int>()==9 || c["progress_assist_mode"].as<int>()==11 || c["progress_assist_mode"].as<int>()==12) {',
      '  if(c["progress_assist_mode"].as<int>()==8 || c["progress_assist_mode"].as<int>()==9 || c["progress_assist_mode"].as<int>()==11 || c["progress_assist_mode"].as<int>()==12 || c["progress_assist_mode"].as<int>()==13) {')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s='#include "common_washout_damper.hpp"\n'+p.read_text()
    s=replace_once(s,'    surface_research::SlowLocalVelocityDamper local_damper;',
      '    surface_research::SlowLocalVelocityDamper local_damper;\n    surface_research::CommonWashoutDamper common_washout;')
    s=replace_once(s,'      differential_damper.reset(); local_damper.reset();',
      '      differential_damper.reset(); local_damper.reset(); common_washout.reset();')
    s=replace_once(s,'if(zero_start_selected && progress_assist_mode!=0 && progress_assist_mode!=3 && progress_assist_mode!=4 && progress_assist_mode!=6 && progress_assist_mode!=8 && progress_assist_mode!=9 && progress_assist_mode!=11 && progress_assist_mode!=12)',
      'if(zero_start_selected && progress_assist_mode!=0 && progress_assist_mode!=3 && progress_assist_mode!=4 && progress_assist_mode!=6 && progress_assist_mode!=8 && progress_assist_mode!=9 && progress_assist_mode!=11 && progress_assist_mode!=12 && progress_assist_mode!=13)')
    s=replace_once(s,'if (progress_assist_mode!=0 && progress_assist_mode!=6 && progress_assist_mode!=8 && progress_assist_mode!=9 && progress_assist_mode!=11 && progress_assist_mode!=12) {',
      'if (progress_assist_mode!=0 && progress_assist_mode!=6 && progress_assist_mode!=8 && progress_assist_mode!=9 && progress_assist_mode!=11 && progress_assist_mode!=12 && progress_assist_mode!=13) {')
    s=replace_once(s,'              if (progress_assist_mode==8 || progress_assist_mode==9 || progress_assist_mode==11 || progress_assist_mode==12) {',
      '              if (progress_assist_mode==8 || progress_assist_mode==9 || progress_assist_mode==11 || progress_assist_mode==12 || progress_assist_mode==13) {')
    s=replace_once(s,'                const auto local_or_differential=(progress_assist_mode==11 || progress_assist_mode==12) ? local_damper.update(now,va,vb) : differential_damper.update(now,va,vb);',
      '                const auto local_or_differential=progress_assist_mode==13 ? common_washout.update(now,va,vb) :\n'
      '                  (progress_assist_mode==11 || progress_assist_mode==12) ? local_damper.update(now,va,vb) : differential_damper.update(now,va,vb);')
    p.chmod(0o644);p.write_text(s)
