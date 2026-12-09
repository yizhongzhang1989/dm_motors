"""Install fixed model-only mode11 on the mode8/9 observer fixture."""
from pathlib import Path
from source_priority import replace_once
def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    (rig/'slow_local_velocity_damper.hpp').write_bytes(Path(__file__).with_name('slow_local_velocity_damper.hpp').read_bytes())
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp';s=p.read_text()
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==6 || c["progress_assist_mode"].as<int>()==8 || c["progress_assist_mode"].as<int>()==9)',
      'c["progress_assist_mode"].as<int>()==6 || c["progress_assist_mode"].as<int>()==8 || c["progress_assist_mode"].as<int>()==9 || c["progress_assist_mode"].as<int>()==11)')
    s=replace_once(s,'  if(c["progress_assist_mode"].as<int>()==8 || c["progress_assist_mode"].as<int>()==9) {',
      '  if(c["progress_assist_mode"].as<int>()==8 || c["progress_assist_mode"].as<int>()==9 || c["progress_assist_mode"].as<int>()==11) {')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s='#include "slow_local_velocity_damper.hpp"\n'+p.read_text()
    s=replace_once(s,'    surface_research::DifferentialVelocityDamper differential_damper;',
      '    surface_research::DifferentialVelocityDamper differential_damper;\n    surface_research::SlowLocalVelocityDamper local_damper;')
    s=replace_once(s,'if(zero_start_selected && progress_assist_mode!=0 && progress_assist_mode!=3 && progress_assist_mode!=4 && progress_assist_mode!=6 && progress_assist_mode!=8 && progress_assist_mode!=9)',
      'if(zero_start_selected && progress_assist_mode!=0 && progress_assist_mode!=3 && progress_assist_mode!=4 && progress_assist_mode!=6 && progress_assist_mode!=8 && progress_assist_mode!=9 && progress_assist_mode!=11)')
    s=replace_once(s,'      differential_damper.reset();','      differential_damper.reset(); local_damper.reset();')
    s=replace_once(s,'if (progress_assist_mode!=0 && progress_assist_mode!=6 && progress_assist_mode!=8 && progress_assist_mode!=9) {',
      'if (progress_assist_mode!=0 && progress_assist_mode!=6 && progress_assist_mode!=8 && progress_assist_mode!=9 && progress_assist_mode!=11) {')
    s=replace_once(s,'              if (progress_assist_mode==8 || progress_assist_mode==9) {',
      '              if (progress_assist_mode==8 || progress_assist_mode==9 || progress_assist_mode==11) {')
    s=replace_once(s,'                const auto extra=differential_damper.update(now,va,vb);',
      '                const auto extra=progress_assist_mode==11 ? local_damper.update(now,va,vb) : differential_damper.update(now,va,vb);')
    p.chmod(0o644);p.write_text(s)
