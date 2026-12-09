#pragma once
// Offline constitutive test: observed rotor motion drives a passive output load.
// This does not predict rotor motion, actuator torque, or a closed-loop rig.
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace driven_transmission {
struct Parameters {
  double inertia, stiffness, damping, half_gap, viscosity, coulomb, stiction, offset;
  void validate() const {
    for (double x : {inertia, stiffness, damping, half_gap, viscosity, coulomb, stiction, offset})
      if (!std::isfinite(x)) throw std::invalid_argument("Nonfinite transmission parameter");
    if (inertia<=0 || stiffness<=0 || damping<0 || half_gap<0 || viscosity<0 ||
        coulomb<0 || stiction<coulomb)
      throw std::invalid_argument("Invalid passive transmission parameter");
  }
};
inline double deadzone(double e, double h) {
  return e>h ? e-h : e < -h ? e+h : 0.;
}
struct Step {
  double q, v, transmission_torque, storage, boundary_work, friction_loss,
    damping_loss, numerical_loss, energy_residual;
};
class OutputLoad {
public:
  OutputLoad(Parameters p, double rotor, double output, double velocity=0)
  : p_(p), rotor_(rotor), q_(output), v_(velocity) {
    p_.validate();
    if (!std::isfinite(rotor) || !std::isfinite(output) || !std::isfinite(velocity))
      throw std::invalid_argument("Nonfinite initial transmission state");
  }
  double storage() const {return potential(rotor_+p_.offset-q_)+.5*p_.inertia*v_*v_;}
  Step step(double next_rotor, double dt) {
    if (!std::isfinite(next_rotor) || !std::isfinite(dt) || dt<=0 || dt>.001)
      throw std::invalid_argument("Finite transmission step in (0,1ms] required");
    const double vm=(next_rotor-rotor_)/dt, e0=rotor_+p_.offset-q_;
    const double efree=next_rotor+p_.offset-q_;
    const double inertial=p_.inertia/dt;
    const double drive=inertial*v_+p_.damping*vm+p_.stiffness*deadzone(efree,p_.half_gap);
    const double limit=v_==0 ? p_.stiction : p_.coulomb;
    double next_v=0;
    if (std::abs(drive)>limit) {
      const double friction=std::copysign(p_.coulomb,drive);
      bool found=false;
      // Backward Euler is piecewise affine. Select the consistent gap branch.
      for (int flank : {0,1,-1}) {
        const double k=flank==0 ? 0 : p_.stiffness;
        const double trial=(inertial*v_+p_.damping*vm+k*(efree-flank*p_.half_gap)-friction)/
          (inertial+p_.damping+p_.viscosity+k*dt);
        const double e=efree-dt*trial;
        const bool consistent=flank==0 ? std::abs(e)<=p_.half_gap :
          flank==1 ? e>=p_.half_gap : e<=-p_.half_gap;
        if (consistent) {next_v=trial;found=true;break;}
      }
      if (!found || next_v*drive<0) throw std::runtime_error("Inconsistent transmission solve");
    }
    const double next_q=q_+dt*next_v, e1=next_rotor+p_.offset-next_q;
    const double spring=p_.stiffness*deadzone(e1,p_.half_gap);
    const double torque=spring+p_.damping*(vm-next_v);
    const double before=storage(), after=potential(e1)+.5*p_.inertia*next_v*next_v;
    const double work=torque*(next_rotor-rotor_);
    const double friction=p_.coulomb*std::abs(next_v)*dt+p_.viscosity*next_v*next_v*dt;
    const double damping=p_.damping*(vm-next_v)*(vm-next_v)*dt;
    const double numerical=.5*p_.inertia*(next_v-v_)*(next_v-v_)+
      spring*(e1-e0)-(potential(e1)-potential(e0));
    const double residual=(after-before)-(work-friction-damping-numerical);
    if (!std::isfinite(after) || numerical < -1e-12 || std::abs(residual)>1e-10)
      throw std::runtime_error("Transmission discrete energy identity failed");
    rotor_=next_rotor;q_=next_q;v_=next_v;
    return {q_,v_,torque,after,work,friction,damping,numerical,residual};
  }
private:
  double potential(double e) const {const double d=deadzone(e,p_.half_gap);return .5*p_.stiffness*d*d;}
  Parameters p_;
  double rotor_,q_,v_;
};
}  // namespace driven_transmission
