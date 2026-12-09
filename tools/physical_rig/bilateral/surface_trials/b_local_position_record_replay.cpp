// Offline accepted-history replay linked with the exact selected model core.
// It verifies implementation/wire encoding, not closed-loop physical prediction.
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <zero_start_spring.hpp>
#include <b_local_position_damper.hpp>
#include <algorithm>
#include <cassert>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
using namespace dm_motor_bilateral_control;
int main(int argc,char**argv){
  assert(argc==3);std::ifstream input(argv[1]);std::ofstream output(argv[2]);assert(input&&output);
  output<<std::setprecision(17);Settings s;s.control_mode=ControlMode::DifferentialTorque;
  s.research_margin_064=true;s.research_half_b_native=true;s.stiffness=500.;s.local_damping=.5;s.coupling_damping=.25;
  s.friction_compensation_fraction=0.;s.validate();std::array<double,2>origins{};
  input>>origins[0]>>origins[1];assert(input);std::array<PeerVelocityFilter,2>filters;
  auto spring=SpringResponse::selected_surface_range(500.);surface_research::BLocalPositionDamper damper;
  std::array<AxisLimits,2>limits{};for(auto&limit:limits)limit.mapping={12.5,50.,10.};
  unsigned count=0;double now;
  while(input>>now){std::array<Sample,2>latest{};
    for(auto&sample:latest)input>>sample.time>>sample.position>>sample.velocity;
    CommonTimePositions positions;input>>positions.time>>positions.position[0]>>positions.position[1];assert(input);
    auto reference=latest;
    for(size_t a=0;a<2;++a)reference[a].velocity=filters[a].update(std::clamp(latest[a].velocity+50./4095.,-50.,50.),latest[a].time);
    auto desired=shared_reference_targets(reference,origins,s);
    desired=surface_research::zero_start_reference(spring,desired,positions,s);
    desired[1].t+=damper.update(latest[1].position,latest[1].time);
    auto result=symmetric_targets(desired,latest,limits,s,1.,{},positions);
    output<<now<<' '<<damper.force();
    for(size_t a=0;a<2;++a){const auto frame=dm_motor::mit_frame(a+1,result.targets[a],limits[a].mapping);
      std::ostringstream bytes;bytes<<std::hex<<std::setfill('0');for(auto b:frame.data)bytes<<std::setw(2)<<unsigned(b);
      output<<' '<<bytes.str()<<' '<<result.estimated_torque[a];}
    output<<'\n';++count;
  }
  assert(input.eof()&&count>0);output.close();assert(output);std::cout<<count<<" offline controller pairs replayed\n";
}
