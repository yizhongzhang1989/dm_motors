"""Build an explicitly selected experimental loader from the frozen producer.

The input is copied into an isolated build. The currently deployed source and
binary are not changed. Each transformation checks the expected original site.
"""


def extend(source):
    def replace(before, after, count=1):
        nonlocal source
        if source.count(before) != count:
            raise ValueError(f'Unexpected producer input: {before!r}')
        source = source.replace(before, after)

    replace('#include "finite_loading_torque_probe.hpp"',
            '#include "finite_loading_torque_probe.hpp"\n#include "finite_loading_velocity_servo.hpp"')
    replace('  surface_research::FiniteLoadingTorqueProbe::Output probe;\n};',
            '  surface_research::FiniteLoadingTorqueProbe::Output probe;\n'
            '  bool servo_enabled{};\n'
            '  surface_research::FiniteLoadingVelocityServo::Output servo;\n'
            '  double servo_reference_position{},servo_elapsed{};\n'
            '  bool servo_fast_reduction{};\n};')
    replace('    out<<"}\\n";\n  }\n}\nstruct Options',
            '''    if(r.servo_enabled) {
      const auto& s=r.servo;
      out<<",\\"velocity_servo\\":{\\"enabled\\":true,\\"entered\\":"<<(r.progress.entered?"true":"false")
        <<",\\"elapsed\\":"<<r.servo_elapsed<<",\\"reference_position\\":"<<r.servo_reference_position
        <<",\\"reference_velocity\\":"<<s.reference_velocity<<",\\"measured_velocity\\":"<<s.measured_velocity
        <<",\\"error\\":"<<s.error<<",\\"integral\\":"<<s.integral_state<<",\\"unlimited\\":"<<s.unlimited
        <<",\\"limited\\":"<<(s.limited?"true":"false")<<",\\"reference_direction\\":"<<s.reference_direction
        <<",\\"reversal\\":"<<(s.reversal?"true":"false")<<",\\"integral_before_handoff\\":"<<s.integral_before_handoff
        <<R"(,"fast_reduction":)"<<(r.servo_fast_reduction?"true":"false")<<'}';
    }
    out<<"}\\n";
  }
}
struct Options''')
    replace('  bool loading_torque_probe{};',
            '  bool loading_torque_probe{},loading_velocity_servo{},loading_fast_reduction{};')
    replace('    else if (key == "--ready-timeout")',
            '''    else if (key == "--loading-velocity-servo") {
      if(value!="0" && value!="1")throw std::runtime_error("Loading velocity servo requires 0 or 1");
      out.loading_velocity_servo=value=="1";
    }
    else if (key == "--loading-fast-reduction") {
      if(value!="0" && value!="1")throw std::runtime_error("Loading fast reduction requires 0 or 1");
      out.loading_fast_reduction=value=="1";
    }
    else if (key == "--ready-timeout")''')
    replace('  const bool any_loading=out.loading_torque_probe ||',
            '''  if(out.loading_fast_reduction && !out.loading_velocity_servo)
    throw std::runtime_error("Fast reduction requires explicit velocity servo selection");
  if(out.loading_velocity_servo && !out.loading_torque_probe)
    throw std::runtime_error("Velocity servo requires explicit progress-gated P0 selection");
  const bool any_loading=out.loading_velocity_servo || out.loading_torque_probe ||''')
    replace('  surface_research::FiniteLoadingTorqueProbe loading_torque_probe;',
            '  surface_research::FiniteLoadingTorqueProbe loading_torque_probe;\n'
            '  surface_research::FiniteLoadingVelocityServo loading_velocity_servo(config.loading_velocity_servo,config.loading_fast_reduction);')
    replace('      loading_torque_probe.withdraw();',
            '      loading_torque_probe.withdraw();\n      loading_velocity_servo.withdraw();')
    replace('      double seed=0.;',
            '      double seed=0.,servo_elapsed=0.;\n'
            '      surface_research::FiniteLoadingVelocityServo::Output servo;')
    replace('          probe=loading_torque_probe.update(now_ns*1e-9,1.+(sample_elapsed-progress.entry_elapsed),seed);',
            '''          if(config.loading_velocity_servo) {
            servo_elapsed=1.+(sample_elapsed-progress.entry_elapsed);
            servo=loading_velocity_servo.update(now_ns*1e-9,servo_elapsed,seed,
              c.feedback_received_steady*1e-9,c.feedback_absolute_position,target.position);
            probe={servo.torque,servo.entry_ff};
          } else {
            probe=loading_torque_probe.update(now_ns*1e-9,1.+(sample_elapsed-progress.entry_elapsed),seed);
          }''')
    replace('        target.torque,seed,config.loading_torque_probe,progress,probe};',
            '        target.torque,seed,config.loading_torque_probe,progress,probe,\n'
            '        config.loading_velocity_servo,servo,target.position,servo_elapsed,config.loading_fast_reduction};')
    replace('    <<",\\"loading_torque_probe\\":"<<(config.loading_torque_probe?"true":"false")',
            '    <<",\\"loading_torque_probe\\":"<<(config.loading_torque_probe?"true":"false")\n'
            '    <<",\\"loading_velocity_servo\\":"<<(config.loading_velocity_servo?"true":"false")\n'
            '    <<",\\"loading_fast_reduction\\":"<<(config.loading_fast_reduction?"true":"false")\n'
            '    <<",\\"loading_velocity_servo_sha256\\":\\""<<LOADING_VELOCITY_SERVO_SHA256<<"\\""')
    replace('      << "\\",\\"loading_torque_probe_sha256\\":\\"" << LOADING_TORQUE_PROBE_SHA256',
            '      << "\\",\\"loading_torque_probe_sha256\\":\\"" << LOADING_TORQUE_PROBE_SHA256\n'
            '      << "\\",\\"loading_velocity_servo_sha256\\":\\"" << LOADING_VELOCITY_SERVO_SHA256')
    replace('      "The 250ms pulse peaks at0.38Nm then requests native velocity-bias compensation through the original endpoint.\\n"',
            '      "The 250ms pulse peaks at0.38Nm then requests native velocity-bias compensation through the original endpoint.\\n"\n'
            '      "Optional --loading-velocity-servo 1 additionally requires --loading-torque-probe 1 and replaces that pulse.\\n"\n'
            '      "It selects bounded PI2/6 with100ms velocity filters and40ms confirmed reference-direction integral handoff.\\n"\n'
            '      "P0/D327 and the original plan remain; FF is limited to0.6Nm and1Nm/s. Separate supervisor admission is required.\\n"\n'
            '      "Optional --loading-fast-reduction 1 selects5Nm/s only toward zero; reverse buildup remains1Nm/s.\\n"')
    return source
