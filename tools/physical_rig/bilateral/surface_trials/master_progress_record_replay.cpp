// Offline accepted-history replay. Link the exact private node core archive.
// Reusing old measurements is an implementation check, not a physical prediction.
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <dm_motor_bilateral_control/zero_start_spring.hpp>
#include <dm_motor_bilateral_control/master_progress_hold.hpp>
#include <cassert>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <algorithm>
using namespace dm_motor_bilateral_control;
int main(int argc,char **argv) {
  assert(argc==3);
  std::ifstream input(argv[1]);std::ofstream output(argv[2]);
  assert(input && output);output<<std::setprecision(17);
  Settings s;s.control_mode=ControlMode::DifferentialTorque;
  s.research_margin_064=true;s.research_cross_velocity_only=true;
  s.stiffness=500.;s.local_damping=.65;s.coupling_damping=.3;
  s.friction_compensation_fraction=0.;s.validate();
  std::array<double,2> origins{};input>>origins[0]>>origins[1];assert(input);
  std::array<PeerVelocityFilter,2> filters;
  auto spring=SpringResponse::selected_range(500.,true);
  surface_research::MasterProgressHold progress;
  std::array<AxisLimits,2> limits{};
  for(auto &limit:limits) {limit.mapping={12.5,50.,10.};}
  unsigned count=0;double ct;
  while(input>>ct) {
    std::array<Sample,2> latest{};
    for(auto &sample:latest) {input>>sample.time>>sample.position>>sample.velocity;}
    CommonTimePositions positions;positions.time=ct;
    input>>positions.position[0]>>positions.position[1];assert(input);
    auto reference=latest;
    for(size_t i=0;i<2;++i) {
      reference[i].velocity=filters[i].update(
        std::clamp(latest[i].velocity+50./4095.,-50.,50.),latest[i].time);
    }
    auto desired=shared_reference_targets(reference,origins,s);
    desired=surface_research::zero_start_reference(spring,desired,positions,s);
    desired[0].t+=progress.update(ct,positions.position[1],s.direction)[0];
    auto result=symmetric_targets(desired,latest,limits,s,1.,{},positions);
    output<<ct;
    for(size_t i=0;i<2;++i) {
      const auto &target=result.targets[i];auto frame=dm_motor::mit_frame(i+1,target,limits[i].mapping);
      const auto &b=frame.data;
      output<<' '<<target.v<<' '<<target.t<<' '<<result.estimated_torque[i]
        <<' '<<(int(b[2])*16+(b[3]>>4))<<' '<<((b[6]&15)*256+int(b[7]));
    }
    output<<'\n';++count;
  }
  assert(input.eof() && count>0);output.close();assert(output);
  std::cout<<count<<" offline dispatches evaluated with private node core\n";
}
