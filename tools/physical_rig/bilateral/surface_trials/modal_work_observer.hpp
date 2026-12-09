#pragma once
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>

namespace surface_research {
// Diagnostic observer only. Does not feed back into the controller or plant.
// A/C opposite encoder directions: x=qA+qC-offset, r=(JA*qA-JC*qC)/(JA+JC).
class ModalWorkObserver {
 public:
  ModalWorkObserver(const std::string & path, double ja, double jc): out_(path), ja_(ja), jc_(jc), mass_(ja+jc), mu_(ja*jc/(ja+jc)) {
    out_ << std::setprecision(17);
    out_ << "time,dt,r_velocity_before,r_velocity_after,x_velocity_before,x_velocity_after,x_before,x_after,rigid_energy_delta,elastic_energy_delta,rigid_motor_work,elastic_motor_work,shaft_damping_work,held_spring_injection,rigid_residual,elastic_residual,branch_torque_error";
    for (const auto *name:{"P","D","V","FF"}) out_ << ",A_" << name << ",C_" << name << ",rigid_" << name << "_work,elastic_" << name << "_work";
    out_ << '\n';
    if (!out_) throw std::runtime_error("Cannot create modal diagnostic");
  }
  template<class Motor> void before(size_t i,const Motor& motor) {
    q_[i]=motor.state().position; v_[i]=motor.state().velocity;
    input_[i]=motor.diagnostic_mit_terms();
  }
  template<class Motor> void after(size_t i,double time,double dt,const Motor& motor,double stiffness,double damping,double x) {
    const double alpha=-std::expm1(-dt/motor.parameters().physics.torque_time_constant);
    for(size_t j=0;j<4;++j) branch_[i][j]=motor.status()==1 ? branch_[i][j]+alpha*(input_[i][j]-branch_[i][j]) : 0.;
    dq_[i]=motor.state().position-q_[i]; newv_[i]=motor.state().velocity; torque_[i]=motor.state().motor_torque;
    double sum=0;for(double b:branch_[i])sum+=b;
    error_[i]=std::abs(sum-torque_[i]);
    if(error_[i]>1e-9)throw std::runtime_error("Modal branch sum does not reproduce physical motor torque");
    if(i!=2||time<25.1||time>=26.3)return;
    const double dr=(ja_*dq_[0]-jc_*dq_[2])/mass_, dx=dq_[0]+dq_[2];
    const double r0=(ja_*v_[0]-jc_*v_[2])/mass_, r1=(ja_*newv_[0]-jc_*newv_[2])/mass_;
    const double w0=v_[0]+v_[2],w1=newv_[0]+newv_[2];
    const double deR=.5*mass_*(r1*r1-r0*r0),deE=.5*mu_*(w1*w1-w0*w0)+.5*stiffness*((x+dx)*(x+dx)-x*x);
    const double workR=(torque_[0]-torque_[2])*dr, workE=(jc_*torque_[0]+ja_*torque_[2])/mass_*dx;
    const double dissip=damping*w0*dx, injection=.5*stiffness*dx*dx;
    out_ << time << ',' << dt << ',' << r0 << ',' << r1 << ',' << w0 << ',' << w1 << ',' << x << ',' << x+dx << ',' << deR << ',' << deE << ',' << workR << ',' << workE << ',' << dissip << ',' << injection << ',' << deR-workR << ',' << deE-workE+dissip-injection << ',' << std::max(error_[0],error_[2]);
    for(size_t j=0;j<4;++j)out_ << ',' << branch_[0][j] << ',' << branch_[2][j] << ',' << (branch_[0][j]-branch_[2][j])*dr << ',' << (jc_*branch_[0][j]+ja_*branch_[2][j])/mass_*dx;
    out_ << '\n';
    if(!out_)throw std::runtime_error("Modal diagnostic write failure");
  }
 private:
  std::ofstream out_;double ja_,jc_,mass_,mu_;
  std::array<double,3> q_{},v_{},newv_{},dq_{},torque_{},error_{};
  std::array<std::array<double,4>,3> input_{},branch_{};
};
}
