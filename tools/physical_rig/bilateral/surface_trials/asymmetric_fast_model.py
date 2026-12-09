"""Install model-only mode7 after the mode6 adapter, retaining its exact path."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    (rig/'asymmetric_fast_assist.hpp').write_bytes(
        Path(__file__).with_name('asymmetric_fast_assist.hpp').read_bytes())
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp'
    s=replace_once(p.read_text(), 'c["progress_assist_mode"].as<int>()==6)',
        'c["progress_assist_mode"].as<int>()==6 || c["progress_assist_mode"].as<int>()==7)')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp'
    s='#include "asymmetric_fast_assist.hpp"\n'+p.read_text()
    s=replace_once(s,'progress_assist_mode!=4 && progress_assist_mode!=6)',
        'progress_assist_mode!=4 && progress_assist_mode!=6 && progress_assist_mode!=7)')
    s=replace_once(s,'    SpringResponse spring_response =',
        '    if (progress_assist_mode==7 && !(zero_start_selected &&\n'
        '      c["stiffness"].as<double>()==500. &&\n'
        '      c["spring_high_frequency_ratio"].as<double>()==.1 &&\n'
        '      c["spring_transition_time"].as<double>()==.5))\n'
        '    {throw std::runtime_error("Mode7 requires K500/HF50/tau.5/zero-start");}\n'
        '    SpringResponse a_fast_response(.14,.5,0.,.02,false);\n'
        '    SpringResponse spring_response =')
    s=replace_once(s,'      spring_response.reset();  // Production STOP retires internal spring state.',
        '      spring_response.reset();  // Production STOP retires internal spring state.\n'
        '      a_fast_response.reset();')
    s=replace_once(s,'              desired = zero_start_selected ?',
        '              std::array<dm_motor::Command,2> fast_desired{};\n'
        '              if (progress_assist_mode==7) {\n'
        '                fast_desired=surface_research::zero_start_reference(\n'
        '                  a_fast_response,desired,*synchronized,settings);\n'
        '              }\n'
        '              desired = zero_start_selected ?')
    s=replace_once(s,'if (progress_assist_mode!=0 && progress_assist_mode!=6) {',
        'if (progress_assist_mode!=0 && progress_assist_mode!=6 && progress_assist_mode!=7) {')
    marker='              if (progress_assist_mode==6) {'
    s=replace_once(s,marker,
        '              if (progress_assist_mode==7) {\n'
        '                const auto fast_output=symmetric_targets(fast_desired,\n'
        '                  control_samples,limits,settings,1,\n'
        '                  ab_ff_probe ? probe_requested : std::array<double,2>{},synchronized);\n'
        '                const auto extra=surface_research::asymmetric_fast_assist(\n'
        '                  result.output.coupling_torque[0],fast_output.coupling_torque[0],\n'
        '                  result.output.coupling_torque[1]);\n'
        '                for (size_t i=0;i<2;++i) {desired[i].t+=extra[i];}\n'
        '                result.output=symmetric_targets(desired,control_samples,limits,settings,1,\n'
        '                  ab_ff_probe ? probe_requested : std::array<double,2>{},synchronized);\n'
        '              }\n'+marker)
    p.chmod(0o644);p.write_text(s)
