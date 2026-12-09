#include "master_acceleration_feedforward.hpp"
#include <cassert>
#include <limits>
using surface_research::MasterAccelerationFeedforward;
static void near(double a,double b){assert(std::abs(a-b)<1e-12);}
int main(){
  using M=MasterAccelerationFeedforward;
  M m;near(m.update(0.,.2,0.,1).torque,0.);
  for(int i=1;i<=1000;++i)near(m.update(i*.002,.2,0.,1).torque,0.);
  m.reset();m.update(0.,0.,0.,1);
  const double v=100./4095.;const auto impulse=m.update(.002,v,0.,1);
  near(impulse.torque,M::inertia*v/M::tau);assert(impulse.torque<=20./4095.);
  for(int i=2;i<=101;++i)near(m.update(i*.002,v,0.,1).torque,impulse.torque*std::exp(-(i-1)*.002/M::tau));
  auto copy=m;auto duplicate=m.update(.202,v,0.,1);near(duplicate.torque,copy.update(.202,v,0.,1).torque);
  int rejected=0;
  for(int k=0;k<6;++k){
    try{m.update(k==0?.1:k==1?.3:.204,k==2?std::numeric_limits<double>::quiet_NaN():k==3?51:v,k==4?1.1:0.,k==5?0:1);}
    catch(const std::invalid_argument&){++rejected;}
  }
  assert(rejected==6);near(m.update(.204,-v,0.,1).torque,copy.update(.204,-v,0.,1).torque);
  M positive,negative,contact,blend;
  for(auto* p:{&positive,&negative,&contact,&blend})p->update(0.,0.,0.,1);
  near(positive.update(.002,50.,0.,1).torque,.1);
  near(negative.update(.002,50.,0.,-1).torque,-.1);
  near(contact.update(.002,50.,1.,1).torque,0.);
  near(blend.update(.002,50.,.75,1).torque,.025);
  positive.reset();near(positive.update(10.,-3.,0.,1).torque,0.);
}
