#include "mit_breakaway_policy.hpp"
#include <functional>
#include <iostream>

using namespace mit_breakaway;
void check(bool b) {if(!b)throw std::runtime_error("Breakaway policy test failed");}
void rejected(std::function<void()> f) {
  bool failed=false;try{f();}catch(const std::invalid_argument&){failed=true;}check(failed);
}
double quantize(double x) {return std::floor((x+12.5)/bin)*bin-12.5;}
int main() {
  // Source deadline cannot be satisfied by reusing one old observation.
  {Policy p(0);p.observe({0,0,0,0,0});p.at(0,0);rejected([&]{p.at(1,.022);});}
  {Policy p(0);p.observe({0,0,0,0,0});rejected([&]{p.observe({0,0,0,0,0});});}
  {Policy p(0);p.observe({0,0,0,0,0});rejected([&]{p.at(1,.002);});}
  // Neither a static shaft nor motion on only one shaft proves joint movement.
  for(int mode=0;mode<3;++mode) {
    Policy p(0);
    for(int i=0;i<=50;++i){double t=i*.002;p.observe({t,quantize(mode==1?t*.04:0),quantize(mode==2?-t*.04:0),0,0});}
    check(!p.moving(.1));
  }
  // Native quantization requires a spare bin, and actual movement in both axes.
  {Policy p(0);for(int i=0;i<=100;++i){double t=i*.002;p.observe({t,quantize(t*.04),quantize(-t*.04),.04,-.04});}
   check(p.moving(.2));check(!p.moving(.206));}
  // Reduced torque between pulses and full finite failure when no motion occurs.
  {Policy p(0);bool saw_pulse=false,saw_between=false;
   for(int i=0;i<=601;++i){double t=i*.002;p.observe({t,0,0,0,0});auto d=p.at(i,t);
    check(d.force>=0 && d.force<=.65);
    if(i==25){check(std::abs(d.force-.02)<1e-12);saw_pulse=true;}
    if(i==26){check(std::abs(d.force-.006)<1e-12);saw_between=true;}}
   check(saw_pulse&&saw_between&&p.phase()==Failed&&!p.witnessed());}
  // An independently moving simulated pair must reach a bounded8ms withdrawal.
  {Policy p(0);double start=-1;bool stopped=false;
   for(int i=0;i<500;++i){double t=i*.002;p.observe({t,quantize(t*.04),quantize(-t*.04),.04,-.04});auto d=p.at(i,t);
    if(d.phase==Withdraw&&start<0)start=t;
    if(start>=0&&t>=start+.010)check(d.force==0);
    if(d.phase==Stop){stopped=true;break;}}
   check(start>0&&p.witnessed()&&stopped);}
  // The slope uses acquired position, not the coarse reported-velocity bin.
  {Policy p(0);for(int i=0;i<=100;++i){double t=i*.002;p.observe({t,0,quantize(-t*.04),0,0});}
   check(p.estimated_c_velocity()<-.037&&p.estimated_c_velocity()>-.043);}
  std::cout<<"{\"scenarios\":10,\"passed\":true,\"hardware_admission\":false}\n";
}
