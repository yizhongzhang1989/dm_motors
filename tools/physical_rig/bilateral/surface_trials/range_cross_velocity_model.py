"""Mode30: original cross-velocity controller with existing range spring map.

Admit only six named stiffness points and fixed B.65/D.3. No estimator,
assistance, dynamics or guard changes. This is a private model range screen.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp';s=p.read_text()
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==25),"Unselected assistance mode");',
        'c["progress_assist_mode"].as<int>()==25 || c["progress_assist_mode"].as<int>()==30),"Unselected assistance mode");')
    s=replace_once(s,'  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);',
        '''  if(c["progress_assist_mode"].as<int>()==30) {
    const double k=s.stiffness;
    const double high=k<=300. ? 35. : k<500. ? 35.+15.*(k-300.)/200. : 50.;
    const double tau=.5+std::max(0.,k-500.)/500.;
    require((k==20. || k==50. || k==100. || k==200. || k==500. || k==1000.) &&
      c["spring_high_frequency_ratio"].as<double>()==high/k &&
      c["spring_transition_time"].as<double>()==tau &&
      c["local_damping"].as<double>()==.65 && c["coupling_damping"].as<double>()==.3 &&
      c["zero_start_spring"].as<bool>(),"Unselected range cross-velocity settings");
  }
  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);''')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s=p.read_text()
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==25;',
        'c["progress_assist_mode"].as<int>()==25 || c["progress_assist_mode"].as<int>()==30;')
    assert s.count('progress_assist_mode!=25)')==2
    s=s.replace('progress_assist_mode!=25)','progress_assist_mode!=25 && progress_assist_mode!=30)')
    p.chmod(0o644);p.write_text(s)
