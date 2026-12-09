"""One fixed mode12 contrast: project mode11 outputs onto the differential pair."""
from pathlib import Path
from source_priority import replace_once
def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    (rig/'differential_projection.hpp').write_bytes(Path(__file__).with_name('differential_projection.hpp').read_bytes())
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp';s=p.read_text()
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==6 || c["progress_assist_mode"].as<int>()==8 || c["progress_assist_mode"].as<int>()==9 || c["progress_assist_mode"].as<int>()==11)',
      'c["progress_assist_mode"].as<int>()==6 || c["progress_assist_mode"].as<int>()==8 || c["progress_assist_mode"].as<int>()==9 || c["progress_assist_mode"].as<int>()==11 || c["progress_assist_mode"].as<int>()==12)')
    s=replace_once(s,'  if(c["progress_assist_mode"].as<int>()==8 || c["progress_assist_mode"].as<int>()==9 || c["progress_assist_mode"].as<int>()==11) {',
      '  if(c["progress_assist_mode"].as<int>()==8 || c["progress_assist_mode"].as<int>()==9 || c["progress_assist_mode"].as<int>()==11 || c["progress_assist_mode"].as<int>()==12) {')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s='#include "differential_projection.hpp"\n'+p.read_text()
    s=replace_once(s,'if(zero_start_selected && progress_assist_mode!=0 && progress_assist_mode!=3 && progress_assist_mode!=4 && progress_assist_mode!=6 && progress_assist_mode!=8 && progress_assist_mode!=9 && progress_assist_mode!=11)',
      'if(zero_start_selected && progress_assist_mode!=0 && progress_assist_mode!=3 && progress_assist_mode!=4 && progress_assist_mode!=6 && progress_assist_mode!=8 && progress_assist_mode!=9 && progress_assist_mode!=11 && progress_assist_mode!=12)')
    s=replace_once(s,'if (progress_assist_mode!=0 && progress_assist_mode!=6 && progress_assist_mode!=8 && progress_assist_mode!=9 && progress_assist_mode!=11) {',
      'if (progress_assist_mode!=0 && progress_assist_mode!=6 && progress_assist_mode!=8 && progress_assist_mode!=9 && progress_assist_mode!=11 && progress_assist_mode!=12) {')
    s=replace_once(s,'              if (progress_assist_mode==8 || progress_assist_mode==9 || progress_assist_mode==11) {',
      '              if (progress_assist_mode==8 || progress_assist_mode==9 || progress_assist_mode==11 || progress_assist_mode==12) {')
    s=replace_once(s,'                const auto extra=progress_assist_mode==11 ? local_damper.update(now,va,vb) : differential_damper.update(now,va,vb);',
      '                const auto local_or_differential=(progress_assist_mode==11 || progress_assist_mode==12) ? local_damper.update(now,va,vb) : differential_damper.update(now,va,vb);\n'
      '                const auto extra=progress_assist_mode==12 ? surface_research::differential_projection(local_or_differential) : local_or_differential;')
    p.chmod(0o644);p.write_text(s)
