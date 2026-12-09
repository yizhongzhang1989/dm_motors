"""Default-unselected finite input overlay; old mechanics and guards untouched."""
from pathlib import Path
import shutil
from source_priority import replace_once


def install(source):
    source=Path(source)
    helper=source/'ac_damped_position40_identification_model.hpp'
    assert not helper.exists()
    shutil.copy2(Path(__file__).with_name(helper.name),helper)
    p=source/'single_probe_profile.hpp';s=p.read_text()
    s=replace_once(s,'#include "vendor/plan.hpp"','#include "vendor/plan.hpp"\n#include "ac_damped_position40_identification_model.hpp"')
    s=replace_once(s,'inline bool emergency_schedule=false;','inline bool emergency_schedule=false;\ninline bool bidirectional_probe=false;')
    s=replace_once(s,'inline void configure_timing(const std::string &name) {','''inline void configure_timing(const std::string &name) {
  if(name.rfind("posbi_",0)==0) {
    for(int elapsed:{0,20,100,23000,23150,23300,23450,23600,23750,23900,24200,24500,24650,24800,24950,25100,25250,25400,25700,26000})
      for(const std::string order:{"same","Afirst2","Cfirst2","Afirst50","Cfirst50"})
        for(int issue:{0,4}) {
          const auto selected="posbi_e"+std::to_string(elapsed)+"_"+order+"_d"+std::to_string(issue);
          if(name!=selected)continue;
          bidirectional_probe=true;emergency_schedule=true;
          const Tick first=go_begin+Tick(elapsed+issue)*32;
          disable_sent=first+(order=="Afirst50"?1600:order=="Afirst2"?64:0);
          a_disable_sent=first+(order=="Cfirst50"?1600:order=="Cfirst2"?64:0);
          finish=std::max(disable_sent,a_disable_sent)+2*latency+64000;
          zero_sent=finish+period;
          return;
        }
    throw std::invalid_argument("Unselected bidirectional finite STOP schedule");
  }''')
    s=replace_once(s,'  if(coast_probe)return static_cast<unsigned>(anchor_code+coast_delta(index));','  if(bidirectional_probe)return ac_damped_position40_identification::position_code(static_cast<int>(index));\n  if(coast_probe)return static_cast<unsigned>(anchor_code+coast_delta(index));')
    s=replace_once(s,'  if(balanced_probe)return static_cast<unsigned>(2047+balanced_c_delta(index));','  if(bidirectional_probe)return ac_damped_position40_identification::force_code(static_cast<int>(index));\n  if(balanced_probe)return static_cast<unsigned>(2047+balanced_c_delta(index));')
    s=replace_once(s,'{return (static_cast<long>(loading_torque_code(index))-2047)*(20./4095.);}',
        '{if(bidirectional_probe)return ac_damped_position40_identification::c_target(static_cast<int>(index)).torque;\n return (static_cast<long>(loading_torque_code(index))-2047)*(20./4095.);}')
    s=replace_once(s,'  auto t=a_hold_target();','  if(bidirectional_probe)return ac_damped_position40_identification::a_target(static_cast<int>(std::clamp<Tick>((k-go_begin)/period,0,13000)));\n  auto t=a_hold_target();')
    p.chmod(0o644);p.write_text(s)
    p=source/'native_probe_fixture.cpp';s=p.read_text()
    s=replace_once(s,'    if(models["ac_moving_coast_profile"]) {','''    if(models["ac_damped_position40_identification_profile"]) {
      namespace bi=ac_damped_position40_identification;
      const auto p=models["ac_damped_position40_identification_profile"];
      if(!bidirectional_probe || !p.IsMap() || p.size()!=7 || p["name"].as<std::string>()!=bi::profile)
        throw std::invalid_argument("Selected finite bidirectional profile required");
      const double ap=p["initial_a_code_phase"].as<double>(),cp=p["initial_c_code_phase"].as<double>();
      constexpr double qbin=25./65535.;
      if((ap!=-.5 && ap!=0. && ap!=.5) || (cp!=-1. && cp!=-.5 && cp!=0. && cp!=.5 && cp!=1.) ||
         p["initial_a"].as<double>()!=bi::initial_a+ap*qbin ||
         p["initial_c"].as<double>()!=bi::initial_c+cp*qbin || p["A_anchor"].as<int>()!=bi::a_anchor || p["C_anchor"].as<int>()!=bi::c_anchor)
        throw std::invalid_argument("Unselected native253 position or phase uncertainty");
      initial_a=p["initial_a"].as<double>();initial_c=p["initial_c"].as<double>();
      native_p_code=328;native_d_code=128;native_p_request=(328+.5)*500./4095.;native_d_request=(128+.5)*5./4095.;
      profile=bi::profile;
    } else if(models["ac_moving_coast_profile"]) {''')
    s=replace_once(s,'    if(moving_mode && !models["ac_moving_coast_profile"])',
        '    if(bidirectional_probe!=bool(models["ac_damped_position40_identification_profile"]))throw std::invalid_argument("Timing/profile mismatch");\n    if(moving_mode && !models["ac_moving_coast_profile"])')
    token='    std::cout<<"\\\"go_time\\\":"<<go_begin*dt'
    s=replace_once(s,token,'''    if(bidirectional_probe)std::cout<<"\\\"bidirectional_identification\\\":{\\\"A_P_code\\\":0,\\\"C_D_code\\\":128,\\\"C_position_delta_codes\\\":86,\\\"hardware_admission\\\":false},";
'''+token)
    p.chmod(0o644);p.write_text(s)
