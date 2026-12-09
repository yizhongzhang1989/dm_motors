#include "onset_coupled_step.hpp"
#include <iostream>
#include <iomanip>
#include <vector>

using dm_motor::simulation::DeviceParameters;
using dm_motor::simulation::VirtualMotor;
void check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
double energy(const std::array<VirtualMotor,2>& motors, const three_motor_rig::Coupling& link) {
  const auto& a=motors[0].state();const auto& c=motors[1].state();
  return .5*motors[0].parameters().physics.inertia*a.velocity*a.velocity+
         .5*motors[1].parameters().physics.inertia*c.velocity*c.velocity+
         link.evaluate(a.position,a.velocity,c.position,c.velocity).energy;
}
int main() {try {
  constexpr double dt=1./32000., ja=.00160795366015, jc=.0014724761255, stiffness=165.524599;
  std::cout<<std::setprecision(17)<<"{\"cases\":[";
  bool first=true;std::vector<double> errors;
  for (int kind=0;kind<5;++kind) for (int refine: {1,2,4}) {
    DeviceParameters a,c;
    a.motor.id=1;c.motor.id=3;a.integration_step=c.integration_step=dt;
    a.physics.inertia=ja;c.physics.inertia=jc;
    a.physics.viscous_friction=c.physics.viscous_friction=0;
    a.physics.coulomb_friction=c.physics.coulomb_friction=0;
    a.physics.static_friction=c.physics.static_friction=0;
    // Deliberately nonzero common velocity and relative energy at disable.
    a.physics.initial_position=.001;c.physics.initial_position=0;
    a.physics.initial_velocity=.2;c.physics.initial_velocity=-.1;
    three_motor_rig::Coupling link;
    link.stiffness=stiffness;link.damping=(kind==1 || kind==3 || kind==4)?.02:0;
    link.half_gap=(kind==2 || kind==3 || kind==4)?.003:0;
    if(kind==4) {
      a.physics.coulomb_friction=.01;a.physics.static_friction=.17;
      c.physics.coulomb_friction=.005;c.physics.static_friction=.02;
    }
    std::array<VirtualMotor,2> motors{{VirtualMotor(a),VirtualMotor(c)}};
    const double initial=energy(motors,link), h=dt/refine;
    double previous=initial,max_gain=0,total_dissipation=0,max_balance=0;
    for(int tick=0;tick<64000*refine;++tick) {
      const auto step=surface_research::coupled_step(motors,link,tick*h,(tick+1)*h);
      const double current=energy(motors,link);
      max_gain=std::max(max_gain,current-previous);
      max_balance=std::max(max_balance,std::abs(current-previous+step.dissipation));
      check(current-previous<=1e-12,"Passive step energy growth");
      total_dissipation+=step.dissipation;previous=current;
      check(motors[0].status()==0 && motors[1].status()==0,"Disabled device changed state");
    }
    check(max_gain<1e-12,"Passive energy increase");
    if(kind!=4)check(std::abs(previous+total_dissipation-initial)<1e-10,"Energy/work balance");
    else check(previous+total_dissipation<=initial+1e-10,"Friction is not dissipative");
    double error=0;
    if(kind==0) {
      const double omega=std::sqrt(stiffness*(1/ja+1/jc));
      const double exact=.001*std::cos(2*omega)+.1/omega*std::sin(2*omega);
      error=std::abs(motors[0].state().position+motors[1].state().position-exact);
      errors.push_back(error);
    }
    if(!first)std::cout<<',';
    first=false;
    std::cout<<"{\"kind\":"<<kind<<",\"refinement\":"<<refine<<",\"initial_energy\":"<<initial
             <<",\"final_energy\":"<<previous<<",\"max_step_gain\":"<<max_gain
             <<",\"link_dissipation\":"<<total_dissipation<<",\"max_balance_residual\":"<<max_balance
             <<",\"analytic_position_error\":"<<error<<'}';
  }
  check(errors[0]>3.5*errors[1] && errors[1]>3.5*errors[2],"Second-order oscillator convergence");
  std::cout<<"],\"passed\":true,\"hardware_admission\":false}\n";
  return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
