"""Install the fixed16ms B-local position branch onto a copy of model190."""
from pathlib import Path
import shutil
from source_priority import replace_once

PROFILE='offline_unloaded_K500_B_position_damping16_v1'

def install(source):
    source=Path(source);rig=source/'probe/three_motor_rig'
    shutil.copyfile(Path(__file__).with_name('b_local_position_damper.hpp'),rig/'b_local_position_damper.hpp')
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp'
    s=replace_once(p.read_text(),
        'c["research_profile"].as<std::string>()=="offline_unloaded_K500_half_B_native_v1"),',
        'c["research_profile"].as<std::string>()=="offline_unloaded_K500_half_B_native_v1" ||\n'
        f'    c["research_profile"].as<std::string>()=="{PROFILE}"),')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s=p.read_text()
    s=replace_once(s,'#include <dm_motor_bilateral_control/common_velocity_response.hpp>',
        '#include <dm_motor_bilateral_control/common_velocity_response.hpp>\n#include "b_local_position_damper.hpp"')
    s=replace_once(s,'      c["research_profile"].as<std::string>()=="offline_unloaded_K500_half_B_native_v1";',
        '      (c["research_profile"].as<std::string>()=="offline_unloaded_K500_half_B_native_v1" ||\n'
        f'       c["research_profile"].as<std::string>()=="{PROFILE}");\n'
        '    const bool b_position_damping=ordinary_c26.enabled && c["research_profile"] &&\n'
        f'      c["research_profile"].as<std::string>()=="{PROFILE}";\n'
        '    surface_research::BLocalPositionDamper b_position_damper;')
    s=replace_once(s,'      spring_response.reset();  // Production STOP retires internal spring state.',
        '      spring_response.reset();  // Production STOP retires internal spring state.\n'
        '      b_position_damper.reset();')
    needle='    if (!trace || !events || !receptions || !controls) {throw std::runtime_error("Cannot write output");}'
    s=replace_once(s,needle,needle+'\n'
        '    std::ofstream b_position_log(std::string(argv[3])+".b-local-damping.csv");\n'
        '    if (!b_position_log) throw std::runtime_error("Cannot write B-local damping observations");\n'
        '    b_position_log << std::setprecision(17) << "controller_time,sample_time,sample_sequence,position,relative_position,filtered_position,velocity,host_torque\\n";')
    needle='''              result.output = symmetric_targets(desired, control_samples, limits, settings, 1,
                ab_ff_probe ? probe_requested : std::array<double, 2>{}, synchronized);'''
    s=replace_once(s,needle,'''              if (b_position_damping) {
                desired[1].t += b_position_damper.update(control_samples[1].position,control_samples[1].time);
                b_position_log << now << ',' << control_samples[1].time << ',' << control_samples[1].sequence
                  << ',' << control_samples[1].position << ',' << b_position_damper.relative_position()
                  << ',' << b_position_damper.state() << ',' << b_position_damper.velocity()
                  << ',' << b_position_damper.force() << '\\n';
              }
'''+needle)
    needle='            ", \\\"native_D_request_by_axis\\\": [1.0,0.5], \\\"native_D_scalar_axis\\\": \\\"A\\\", \\\"effective_DC_local_damping_by_axis\\\": [0.5,0.0]" : "")'
    s=replace_once(s,needle,
        '            (b_position_damping ?\n'
        '              ", \\\"native_D_request_by_axis\\\": [1.0,0.5], \\\"native_D_scalar_axis\\\": \\\"A\\\", \\\"effective_DC_local_damping_by_axis\\\": [0.5,0.5], \\\"B_host_local_D\\\": 0.5, \\\"B_position_tau\\\": 0.016" :\n'
        '              ", \\\"native_D_request_by_axis\\\": [1.0,0.5], \\\"native_D_scalar_axis\\\": \\\"A\\\", \\\"effective_DC_local_damping_by_axis\\\": [0.5,0.0]") : "")')
    p.chmod(0o644);p.write_text(s)
