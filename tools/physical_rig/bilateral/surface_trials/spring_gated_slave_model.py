"""Private mode26: load-aligned finite A-progress assistance to B.

Extends the unchanged private mode25 fixture. The optional diagnostic stream
records gate inputs; neither the core allocator nor physical guards change.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig = Path(source) / 'probe/three_motor_rig'
    helper = rig / 'spring_gated_slave_assist.hpp'
    assert not helper.exists()
    helper.write_bytes(Path(__file__).with_name(helper.name).read_bytes())
    p = rig / 'ordinary_k20_cp82d32_26_profile.hpp'
    s = p.read_text()
    token = 'c["progress_assist_mode"].as<int>()==25)'
    assert s.count(token) == 4
    s = s.replace(token, 'c["progress_assist_mode"].as<int>()==25 || c["progress_assist_mode"].as<int>()==26)')
    p.chmod(0o644); p.write_text(s)
    p = rig / 'fixture.cpp'
    s = '#include "spring_gated_slave_assist.hpp"\n' + p.read_text()
    s = replace_once(s, 'c["progress_assist_mode"].as<int>()==25;',
                     'c["progress_assist_mode"].as<int>()==25 || c["progress_assist_mode"].as<int>()==26;')
    assert s.count('progress_assist_mode!=25)') == 2
    s = s.replace('progress_assist_mode!=25)', 'progress_assist_mode!=25 && progress_assist_mode!=26)')
    s = replace_once(s, '    research_power_observer::open(argv[3], PHYSICS_HZ);',
        '''    research_power_observer::open(argv[3], PHYSICS_HZ);
    std::ofstream spring_gate_trace;
    if (progress_assist_mode==26) {
      spring_gate_trace.open(std::string(argv[3])+".spring-gate.csv");
      if (!spring_gate_trace) {throw std::runtime_error("Cannot open spring gate observer");}
      spring_gate_trace<<std::setprecision(17)<<"tick,time,a_position,spring_b,grant,extra_b\\n";
    }''')
    s = replace_once(s, '              if (progress_assist_mode==25) {',
                     '              if (progress_assist_mode==25 || progress_assist_mode==26) {')
    s = replace_once(s,
        '                const auto boost=slave_progress_hold.update(synchronized->time,synchronized->position[0],settings.direction);',
        '''                const auto grant=slave_progress_hold.update(synchronized->time,synchronized->position[0],settings.direction);
                const auto boost=progress_assist_mode==26 ?
                  surface_research::spring_gated_slave_assist(grant[1],observer_base.coupling_torque[1]) : grant;
                if (progress_assist_mode==26) {
                  spring_gate_trace<<k<<','<<synchronized->time<<','<<synchronized->position[0]<<','
                    <<observer_base.coupling_torque[1]<<','<<grant[1]<<','<<boost[1]<<'\\n';
                  if (!spring_gate_trace) {throw std::runtime_error("Spring gate observer write failure");}
                }''')
    s = replace_once(s, '          << ((progress_assist_mode==23 || progress_assist_mode==25) ?',
        '          << ((progress_assist_mode==23 || progress_assist_mode==25 || progress_assist_mode==26) ?')
    p.chmod(0o644); p.write_text(s)
