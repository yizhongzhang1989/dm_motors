#include "core.hpp"
#include "generated_config.hpp"
#include "../bilateral/native_stream/plan.hpp"
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

using namespace spatial_ripple;
namespace {
int checks = 0;
void require(bool ok, const char *why) {
  ++checks;
  if (!ok) throw std::runtime_error(why);
}
bool bits(double a, double b) { return std::memcmp(&a, &b, sizeof a) == 0; }
Target convert(const rig_plan::Target &a) { return {a.position,a.velocity,a.kp,a.kd,a.torque}; }
bool neutral(const Target &a) {
  return a.position==0 && a.velocity==0 && a.kp==0 && a.kd==0 && a.torque==0;
}
bool same(const Target &a, const Target &b) {
  return bits(a.position,b.position)&&bits(a.velocity,b.velocity)&&bits(a.kp,b.kp)&&bits(a.kd,b.kd)&&bits(a.torque,b.torque);
}
Feedback feedback(std::uint64_t count=1, double now=100., double q=-327.) {
  return {count,now-.001,now-.0002,q,42};
}
Core fresh_core(double now=100.) {
  Core c(Config{},42);
  require(c.observe(feedback(1,now)), "initial feedback");
  require(c.start(now), "start");
  return c;
}
Target cruise() { return {0,-.3,0,1.305,-.0947990125}; }
void expect_fault(Core &c, Fault expected, double now=100.) {
  auto out=c.sample(now,cruise(),false);
  require(c.fault()==expected && out.fault==expected, "expected latched fault");
  require(neutral(out.target), "fault target neutral");
  require(!c.observe(feedback(999,now+.001)), "fault cannot recover on observation");
  require(!c.start(now+.001), "fault cannot restart");
}

void sign_and_quantization() {
  Config cfg;
  require(frozen_config_matches(cfg), "C++ defaults exactly match frozen JSON literals");
  double bound=0;
  for (const auto &p:cfg.components) {
    std::complex<double> B(p.beta_real,p.beta_imag), H(p.h_real,p.h_imag);
    bound += cfg.alpha*std::abs(B)/std::abs(H);
    for (double direction:{-1.,1.}) {
      auto Hsigned=direction<0 ? std::conj(H) : H;
      auto C=-cfg.alpha*B/Hsigned;
      for (int j=0;j<151;++j) {
        double phase=direction*j*.173;
        auto e=std::polar(1.,phase);
        double residual=std::real((B+Hsigned*C)*e);
        double expected=(1-cfg.alpha)*std::real(B*e);
        require(std::abs(residual-expected)<1e-18, "positive/negative real-signal inversion");
      }
    }
    auto wrong=-cfg.alpha*B/H;
    require(std::abs(B+std::conj(H)*wrong-(1-cfg.alpha)*B)>1e-5,
            "wrong positive-frequency denominator is detected");
  }
  require(bound<(cfg.cap_codes-.5)*cfg.quantum,"analytic cap headroom");
  int minimum=0, maximum=0;
  double max_error=0;
  for(int j=0;j<200000;++j) {
    double theta=(2*pi/120)*j/200000;
    double u=0;
    for (const auto &p:cfg.components) {
      auto C=-cfg.alpha*std::complex<double>(p.beta_real,p.beta_imag)/
        std::conj(std::complex<double>(p.h_real,p.h_imag));
      u+=std::real(C*std::polar(1.,p.order*theta));
    }
    int code=static_cast<int>(std::llround(u/cfg.quantum));
    minimum=std::min(minimum,code); maximum=std::max(maximum,code);
    max_error=std::max(max_error,std::abs(code*cfg.quantum-u));
  }
  require(minimum==-5 && maximum==4,"combined dense-phase quantization range");
  require(max_error<=cfg.quantum/2,"combined rounding pointwise bound");
  require(std::llround(.5)==1 && std::llround(-.5)==-1,"rounding tie convention");
}

void complete_finite_trial(const rig_plan::Plan &plan, bool apply) {
  Core core(Config{},42);
  // Use the identical captured start and elapsed for core and production parser.
  const double start=2388000.;
  require(core.observe(feedback(1,start)),"trial initial feedback");
  require(core.start(start),"trial start");
  int nonzero=0;
  for(int tick=0;tick<=7550;++tick) {
    double now=start+tick*.002;
    double elapsed=now-start;
    double q=-327.-.29*elapsed+.0003*std::sin(2*pi*33.2*elapsed);
    if(tick>0) require(core.observe(feedback(tick+1,now,q)),"trial fresh feedback");
    auto base=convert(plan.sample(2,elapsed));
    auto step=core.sample(now,base,apply);
    require(step.fault==Fault::None,"full trial remains healthy");
    require(step.feedback.count==static_cast<std::uint64_t>(tick+1),"exact sample lineage");
    require(bits(step.advanced_phase_position,q-.29*.0023),"fixed lead; no age addition");
    require(std::abs(step.candidate_code)<=6 && !step.clipped,"code hard cap never clips");
    require(bits(step.target.position,base.position)&&bits(step.target.velocity,base.velocity)&&
      bits(step.target.kp,base.kp)&&bits(step.target.kd,base.kd),"only FF may change");
    if(!apply) {
      require(same(step.target,base),"shadow preserves all base bits");
      require(step.applied_code==0,"shadow never applies candidate");
    } else {
      require(step.applied_code==step.candidate_code,"apply uses exact candidate");
      if(step.applied_code) ++nonzero;
    }
    if(elapsed>=10.05) require(neutral(step.target),"full all-fields-zero neutral tail");
    if(elapsed<=.8 || elapsed>=9.3)
      require(step.candidate_code==0,"outside envelope no perturbation");
    require(step.finished==(elapsed>=15.1),"finite finish boundary");
  }
  if(apply) require(nonzero>1000,"nontrivial correction actually exercised");
  require(core.envelope(.8)==0 && core.envelope(2.05)==1 &&
    core.envelope(8.05)==1 && core.envelope(9.3)==0,"envelope exact endpoints");
  require(std::abs(core.envelope(1.425)-.5)<1e-14 &&
    std::abs(core.envelope(8.675)-.5)<1e-14,"half-cosine taper midpoints");
}

void guard_tests() {
  {Core c(Config{},42); require(!c.start(100),"missing sample cannot start"); expect_fault(c,Fault::MissingFeedback);}
  {Core c(Config{},42); expect_fault(c,Fault::NotStarted);}
  {auto c=fresh_core(); require(!c.start(100),"double start"); expect_fault(c,Fault::StartedTwice);}
  {auto c=fresh_core(); auto f=feedback(2,100.002); f.identity=43; require(!c.observe(f),"wrong identity"); expect_fault(c,Fault::IdentityMismatch);}
  for(int field=0;field<3;++field) for(double bad:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    auto c=fresh_core(); auto f=feedback(2,100.002);
    if(field==0)f.receive_time=bad; else if(field==1)f.callback_time=bad; else f.position=bad;
    require(!c.observe(f),"reject nonfinite feedback field"); expect_fault(c,Fault::InvalidFeedback);
  }
  {auto c=fresh_core(); auto f=feedback(2,100.002); f.receive_time=f.callback_time+.001;
    require(!c.observe(f),"RX cannot postdate callback"); expect_fault(c,Fault::FutureFeedback);}
  {auto c=fresh_core(); require(c.observe(feedback(2,100.003)),"future callback stored until sampling"); expect_fault(c,Fault::FutureFeedback,100.002);}
  {auto c=fresh_core(); auto f=feedback(1,100); f.position+=1e-6;
    require(!c.observe(f),"changed duplicate"); expect_fault(c,Fault::DuplicateMismatch);}
  {auto c=fresh_core(); auto f=feedback(2,99.999);
    require(!c.observe(f),"RX regression"); expect_fault(c,Fault::FeedbackRegression);}
  {auto c=fresh_core(); auto f=feedback(2,100.001); f.receive_time=99.9991; f.callback_time=99.9995;
    require(!c.observe(f),"callback regression"); expect_fault(c,Fault::FeedbackRegression);}
  {auto c=fresh_core(); require(c.observe(feedback(4,100.002)),"count gaps allowed");
    auto f=feedback(3,100.003); require(!c.observe(f),"count regression"); expect_fault(c,Fault::FeedbackRegression);}
  {auto c=fresh_core(); auto original=feedback(1,100); original.callback_time=100.007;
    require(c.observe(original),"identical repeated DDS payload allowed");
    auto step=c.sample(100.004,cruise(),false);
    require(step.feedback.callback_time==feedback(1,100).callback_time,"duplicate never refreshes callback");
    require(step.fault==Fault::None,"first held sample fresh");
    require(c.sample(100.008,cruise(),false).fault==Fault::None,"held age9ms accepted");
    expect_fault(c,Fault::StaleFeedback,100.010);
  }
  {auto c=fresh_core(); expect_fault(c,Fault::LoopGap,100.0061);}
  {auto c=fresh_core(); expect_fault(c,Fault::ClockRegression,99.999);}
  {auto c=fresh_core(); auto s=c.sample(100,cruise(),false); require(s.fault==Fault::None,"first mode");
    s=c.sample(100.002,cruise(),true); require(s.fault==Fault::ModeChanged&&neutral(s.target),"no mode switch in session");}
  for(int field=0;field<5;++field) {
    auto c=fresh_core(); auto b=cruise();
    if(field==0)b.position=1.; else if(field==1)b.velocity=.1; else if(field==2)b.kp=1.;
    else if(field==3)b.kd=.8; else b.torque=std::numeric_limits<double>::quiet_NaN();
    auto out=c.sample(100,b,false); require(out.fault==Fault::InvalidBase&&neutral(out.target),"invalid base fails neutral");
  }
  {auto c=fresh_core(); c.fail(); expect_fault(c,Fault::External);}
  for(int variant=0;variant<5;++variant) {
    auto cfg=Config{};
    if(variant==0)cfg.alpha=.26; else if(variant==1)cfg.lead_seconds=.0024;
    else if(variant==2)cfg.components[0].order=721; else if(variant==3)cfg.components[0].h_real=std::numeric_limits<double>::quiet_NaN();
    else cfg.components[0].beta_real=.0009;
    bool threw=false; try {Core c(cfg,42);}catch(const std::invalid_argument&){threw=true;}
    require(threw,"invalid fixed configuration rejected");
  }
}
}

int main(int argc,char **argv) {
  try {
    auto path=argc>1 ? std::filesystem::path(argv[1]) : std::filesystem::path(__FILE__).parent_path()/"base_plan.csv";
    std::ifstream input(path);
    require(input.good(),"base asset readable");
    auto plan=rig_plan::parse(input);
    require(plan.axes.size()==1 && plan.axes.count(2)==1,"B-only base plan");
    require(plan.axes.at(2).size()==7551 && plan.duration==15.1,"base geometry");
    sign_and_quantization();
    complete_finite_trial(plan,false);
    complete_finite_trial(plan,true);
    guard_tests();
    std::cout << "PASS " << checks << " assertions; sign, full finite shadow/apply, quantization, source/clock/fault guards\n";
    return 0;
  } catch(const std::exception &e) {
    std::cerr << "FAIL after " << checks << " assertions: " << e.what() << '\n';
    return 1;
  }
}
