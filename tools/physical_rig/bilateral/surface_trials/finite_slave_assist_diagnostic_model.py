"""Model-only reuse of the reviewed finite A-progress, spring-gated B assist.

This compares the old 0.06 Nm mechanism on the K20 slow-stroke baseline.
It does not identify friction, qualify hardware, or alter the controller core.
The original helper's 2 mrad/300 ms permission and 30 ms response are retained.
"""
from pathlib import Path

from source_priority import replace_once


def install(source):
    source = Path(source)
    rig = source / 'probe/three_motor_rig'
    for name in ('master_progress_hold.hpp', 'slave_progress_hold.hpp',
                 'spring_gated_slave_assist.hpp'):
        path = rig / name
        assert not path.exists()
        path.write_bytes(Path(__file__).with_name(name).read_bytes())
    path = rig / 'ordinary_k20_cp82d32_26_profile.hpp'
    text = replace_once(path.read_text(), '  auto restored=YAML::Clone(c);', '''  if (c["diagnostic_finite_slave_assist"]) {
    require(c["diagnostic_finite_slave_assist"].IsScalar(),
      "Finite slave assistance requires an explicit boolean");
    const bool enabled=c["diagnostic_finite_slave_assist"].as<bool>();
    require(!enabled || (range && s.stiffness==20. &&
      c["local_damping"].as<double>()==.5 && c["coupling_damping"].as<double>()==.25),
      "Finite slave assistance diagnostic is fixed K20/B.5/D.25 only");
  }
  auto restored=YAML::Clone(c); restored.remove("diagnostic_finite_slave_assist");''')
    path.chmod(0o644)
    path.write_text(text)
    path = rig / 'fixture.cpp'
    text = '#include "spring_gated_slave_assist.hpp"\n' + path.read_text()
    text = replace_once(text, '    const auto ordinary_c26 = ordinary_k20_c26::read_selection(c);',
        '    const auto ordinary_c26 = ordinary_k20_c26::read_selection(c);\n'
        '    const bool finite_slave_assist=c["diagnostic_finite_slave_assist"] &&\n'
        '      c["diagnostic_finite_slave_assist"].as<bool>();\n'
        '    surface_research::SlaveProgressHold slave_progress_hold;')
    text = replace_once(text, '    std::ofstream probe_events;', '''    std::ofstream finite_assist_trace;
    if (finite_slave_assist) {
      finite_assist_trace.open(std::string(argv[3])+".finite-assist.csv");
      if (!finite_assist_trace) {throw std::runtime_error("Cannot write finite assist trace");}
      finite_assist_trace<<std::setprecision(17)
        <<"tick,source_time,position_a,permission,spring_b,assist_b,base_ff_b,full_ff_b\\n";
    }
    std::ofstream probe_events;''')
    text = replace_once(text, '      spring_response.reset();  // Production STOP retires internal spring state.',
        '      slave_progress_hold.reset();\n'
        '      spring_response.reset();  // Production STOP retires internal spring state.')
    anchor = '''              result.output = symmetric_targets(desired, control_samples, limits, settings, 1,
                ab_ff_probe ? probe_requested : std::array<double, 2>{}, synchronized);
              if (finite_probe) {'''
    text = replace_once(text, anchor, '''              result.output = symmetric_targets(desired, control_samples, limits, settings, 1,
                ab_ff_probe ? probe_requested : std::array<double, 2>{}, synchronized);
              if (finite_slave_assist) {
                const auto base=result.output;
                const auto permission=slave_progress_hold.update(
                  synchronized->time,synchronized->position[0],settings.direction);
                const auto boost=surface_research::spring_gated_slave_assist(
                  permission[1],base.coupling_torque[1]);
                desired[1].t+=boost[1];
                result.output=symmetric_targets(desired,control_samples,limits,settings,1,
                  ab_ff_probe ? probe_requested : std::array<double,2>{},synchronized);
                finite_assist_trace<<k<<','<<synchronized->time<<','<<synchronized->position[0]<<','
                  <<permission[1]<<','<<base.coupling_torque[1]<<','<<boost[1]<<','
                  <<base.targets[1].t<<','<<result.output.targets[1].t<<'\\n';
                if (!finite_assist_trace) {throw std::runtime_error("Finite assist trace failed");}
              }
              if (finite_probe) {''')
    path.chmod(0o644)
    path.write_text(text)
