#pragma once
#include "b_contract.hpp"
#include <algorithm>
namespace b_positioning {
struct Governor {
 double accumulator=(2050.+.5)*20./4095.-10.;
 unsigned ticks=0;int force_code=2050,phase=0;
 double phase_started=0.,load_started=-1.,withdraw_started=-1.,withdraw_origin=0.,last_elapsed=-1.;
 bool complete()const{return phase==6;}
 rig_plan::Target tick(double elapsed,double absolute,double velocity){
  if(!std::isfinite(elapsed)||!std::isfinite(absolute)||!std::isfinite(velocity)||elapsed<0||elapsed>=30||elapsed<last_elapsed||std::abs(velocity)>.5||ticks>=15000)throw std::runtime_error("B surface governor input/deadline");
  last_elapsed=elapsed;++ticks;
  if(phase==0){
   if(elapsed>=16.)throw std::runtime_error("B surface approach deadline");
   if(elapsed>=.5&&absolute<=near_entry){phase=1;phase_started=elapsed;load_started=elapsed;}
  }
  if(phase>=1&&phase<=3&&elapsed-phase_started>=2.){++phase;phase_started=elapsed;}
  if(phase==4&&elapsed-phase_started>=1.){phase=5;phase_started=elapsed;withdraw_started=elapsed;withdraw_origin=absolute;accumulator=(2050.+.5)*20./4095.-10.;}
  if(phase==5){
   if(absolute-withdraw_origin>=.040){phase=6;phase_started=elapsed;}
   else if(elapsed-phase_started>=6.)throw std::runtime_error("B surface withdrawal deadline");
  }
  if(phase==0||phase==5){
   const double desired=phase==0?-.02:.02;
   accumulator=std::clamp(accumulator+std::clamp(4.*(desired-velocity),-.1,.1)*.002,(1990.+.5)*20./4095.-10.,(2106.+.5)*20./4095.-10.);
   force_code=std::clamp(code(accumulator,-10,10,4095),1990,2106);
  }else force_code=(phase==1||phase==3)?2019:phase==2?1999:2050;
  const rig_plan::Target out{0.,0.,0.,819.5*5./4095.,(force_code+.5)*20./4095.-10.};target(out);return out;
 }
};
}
