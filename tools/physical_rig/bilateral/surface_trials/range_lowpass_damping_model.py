"""Fixed native/own-lowpass frequency allocation on the existing HF50 range.

Uses the unchanged phase161 helper. Research model only, B=.5,Dc=.25;
no new coefficients or hardware admission. Defaultfalse preserves old math.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source=Path(source);rig=source/'probe/three_motor_rig'
    (rig/'own_lowpass_damping_reference.hpp').write_bytes(Path(__file__).with_name('own_lowpass_damping_reference.hpp').read_bytes())
    path=source/'include/dm_motor_bilateral_control/bilateral.hpp'
    s=replace_once(path.read_text(),'struct Settings\n{','struct Settings\n{\n  bool research_range_native_lowpass{false};  // Fixed model-only B.5/Dc.25 allocation.\n');path.write_text(s)
    path=source/'src/bilateral.cpp';s=replace_once(path.read_text(),'return {0, 2 * settings.coupling_damping + settings.local_damping};','return {0, 2 * settings.coupling_damping + settings.local_damping +\n        (settings.research_range_native_lowpass ? -.2 : 0.)};')
    s=replace_once(s,'void Settings::validate() const\n{','''void Settings::validate() const
{
  if (research_range_native_lowpass && (!research_overrun_range ||
    control_mode!=ControlMode::DifferentialTorque || coupling_mode!=CouplingMode::Bilateral ||
    local_damping!=.5 || coupling_damping!=.25 || !research_margin_064 ||
    friction_compensation_enabled || nearest_feedforward ||
    extra_viscous!=std::array<double,2>{{0.,0.}}))
  {throw std::invalid_argument("Range lowpass requires HF50 range with fixed B.5/Dc.25 without assistance");}
''');path.write_text(s)
    path=rig/'ordinary_k20_cp82d32_26_profile.hpp';s=replace_once(path.read_text(),'  auto restored=YAML::Clone(c);','''  if (c["range_native_lowpass_damping"]) {
    const auto flag=c["range_native_lowpass_damping"];
    require(flag.IsScalar() && (flag.Scalar()=="true" || flag.Scalar()=="false"),
      "Range lowpass requires literal true/false");
    require(!flag.as<bool>() || (range && c["local_damping"].as<double>()==.5 &&
      c["coupling_damping"].as<double>()==.25 &&
      (!c["c_fd_on_neutral_observation"] || !c["c_fd_on_neutral_observation"].as<bool>())),
      "Range lowpass comparison requires fixed B.5/Dc.25 and original C neutral schedule");
  }
  auto restored=YAML::Clone(c); restored.remove("range_native_lowpass_damping");''')
    s=replace_once(s,'native_gains(s).kd==2*s.coupling_damping+s.local_damping,"Ordinary native gains changed"','native_gains(s).kd==2*s.coupling_damping+s.local_damping+(s.research_range_native_lowpass ? -.2 : 0.),"Selected range native gains changed"');path.write_text(s)
    path=rig/'fixture.cpp';s='#include "own_lowpass_damping_reference.hpp"\n'+path.read_text()
    s=replace_once(s,'    Settings settings; settings.research_margin_064=ordinary_c26.enabled;','''    const bool range_lowpass=c["range_native_lowpass_damping"] && c["range_native_lowpass_damping"].as<bool>();
    std::array<surface_research::OwnLowpassDampingReference,2> lowpass_reference;
    Settings settings; settings.research_range_native_lowpass=range_lowpass; settings.research_margin_064=ordinary_c26.enabled;''')
    s=replace_once(s,'    double spring_raw = 0;','''    std::ofstream lowpass_trace;
    if (range_lowpass) {
      lowpass_trace.open(std::string(argv[3])+".native-lowpass.csv");
      if (!lowpass_trace) throw std::runtime_error("Cannot write range lowpass trace");
      lowpass_trace<<std::setprecision(17)<<"tick,time_a,time_b,raw_va,raw_vb,lp_va,lp_vb,extra_ff_a,extra_ff_b,kd_request\\n";
    }
    double spring_raw = 0;''')
    s=replace_once(s,'      spring_response.reset();  // Production STOP retires internal spring state.','      for (auto & filter:lowpass_reference) filter.reset();\n      spring_response.reset();  // Production STOP retires internal spring state.')
    s=replace_once(s,'            for (size_t i = 0; i < 2; ++i) {desired[i].t = friction[i];}\n            spring_raw =','''            for (size_t i = 0; i < 2; ++i) {desired[i].t = friction[i];}
            if (range_lowpass) {
              std::array<double,2> extra{};
              for(size_t i=0;i<2;++i) {
                const double centered=std::clamp(control_samples[i].velocity +
                  limits[i].direction*limits[i].mapping.v/4095.,-limits[i].mapping.v,limits[i].mapping.v);
                extra[i]=lowpass_reference[i].update(control_samples[i].time,centered);
                desired[i].t+=extra[i];
              }
              lowpass_trace<<k<<','<<control_samples[0].time<<','<<control_samples[1].time<<','
                <<control_samples[0].velocity<<','<<control_samples[1].velocity<<','
                <<lowpass_reference[0].filtered_velocity()<<','<<lowpass_reference[1].filtered_velocity()<<','
                <<extra[0]<<','<<extra[1]<<','<<native_gains(settings).kd<<'\\n';
              if(!lowpass_trace)throw std::runtime_error("Range lowpass trace failed");
            }
            spring_raw =''')
    key='          << ", \\"native_P_request\\": 0, \\"native_D_request\\": "'
    # Add metadata only when selected, preserving unselected summary serialization.
    key='          << ", \\"native_P_request\\": 0, \\"native_D_request\\": "'.replace('\\\\','\\')
    assert key in s
    s=replace_once(s,key,'          << (range_lowpass ? ", \\"range_native_lowpass_damping\\": true, \\"own_lowpass_tau\\": 0.03, \\"own_lowpass_coefficient\\": -0.2" : "")\n'.replace('\\\\','\\')+key)
    path.write_text(s)
