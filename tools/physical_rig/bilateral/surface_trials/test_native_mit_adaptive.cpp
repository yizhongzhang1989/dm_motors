#include "native_mit_adaptive.hpp"
#include <functional>
#include <iostream>
#include <vector>
using namespace native_mit_adaptive;
void check(bool value) {if(!value)throw std::runtime_error("Native adaptive assertion");}
void rejects(const std::function<void()> & f) {
  bool failed=false;try{f();}catch(const std::invalid_argument&){failed=true;}check(failed);
}
double q(double x) {return std::floor((x+12.5)/bin)*bin-12.5;}
int main() {
  {Policy p(0);p.observe({0,0,0,0,0});p.at(0,0);
   p.observe_axis(false,.002,0,0);p.at(1,.002);
   p.observe_axis(false,.004,0,0);p.at(2,.004);
   p.observe_axis(false,.006,0,0);rejects([&]{p.at(3,.006);});}
  {Policy p(0);p.observe({0,0,0,0,0});rejects([&]{p.observe_axis(true,0,0,0);});}
  {Policy p(0);p.observe({0,0,0,0,0});rejects([&]{p.observe_axis(false,.00401,0,0);});}
  {Policy p(0);p.observe({.001,0,0,0,0});rejects([&]{p.at(0,0);});}
  {Policy p(0);p.observe({0,0,0,0,0});p.at(0,0);
   p.observe({.004,0,0,0,0});rejects([&]{p.at(1,.0041);});}
  {Policy p(0);p.observe({0,0,0,0,0});rejects([&]{p.at(1,.002);});}
  struct Event {double time;bool axis_a;double position,velocity;};
  for(int moving_axes:{1,2}) {
    std::vector<Event> input;
    for(int n=0;n<3500;++n)for(bool axis_a:{true,false}) {
      const double time=n*.002+(axis_a?0.:.0007)+.00015*std::sin(n*.7);
      const double sign=axis_a?1.:-1.;
      const bool moving=!axis_a||moving_axes==2;
      const double position=moving?sign*.06*std::clamp(time-.07,0.,.23):0.;
      const double velocity=moving&&time>.07&&time<.30?sign*.06:0.;
      input.push_back({time,axis_a,q(position),velocity});
    }
    std::sort(input.begin(),input.end(),[](const Event&a,const Event&b){return a.time<b.time;});
    Policy p(.02);size_t next=0;bool withdraw=false,stop=false,failed=false;double slope=0;
    for(int tick=0;tick<=3001;++tick) {
      const double now=.02+tick*.002+(tick? .0001*std::sin(tick*.4):0.);
      while(next<input.size()&&input[next].time<=now-.001) {
        const auto &e=input[next++];p.observe_axis(e.axis_a,e.time,e.position,e.velocity);
      }
      const auto d=p.at(tick,now);
      check(d.force>=0&&d.force<=.65&&d.damping_code>=164&&d.damping_code<=491);
      if(d.phase==Withdraw){withdraw=true;check(p.moving(now));check(d.damping_code==164);}
      if(now>.19&&now<.195)slope=p.estimated_c_velocity();
      if(d.phase==Stop){stop=true;break;}
      if(d.phase==Failed){failed=true;break;}
    }
    if(moving_axes==2){check(withdraw&&stop&&!failed);check(slope<-.05&&slope>-.07);}
    else check(!withdraw&&!stop&&failed);
  }
  std::cout<<"8 asynchronous chronology/motion scenarios passed; no hardware admission\n";
}
