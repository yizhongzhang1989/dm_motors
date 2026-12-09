#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace surface_research {
// Experimental B feedforward from received A positions only. No B velocity,
// error integral, torque observer or plant truth. This is active assistance,
// not friction calibration or passivity. The complete pair must still pass
// native encoding, torque budgets and the existing independent supervision.
class MasterDisplacementFeedforward {
 public:
  static constexpr double bin=25./65535., horizon=.080, tau=.020;
  static constexpr double limit=.10, scale=4.*bin, max_gap=.020;
  static constexpr std::size_t capacity=256;
  struct Step {
    double output{}, filtered{}, target{}, displacement{};
    bool history_ready{};
  };

  Step update(double time,double qa,double contact_weight,int direction) {
    if(!std::isfinite(time)||time<0||!std::isfinite(qa)||
       !std::isfinite(contact_weight)||contact_weight<0||contact_weight>1||
       (direction!=1&&direction!=-1))
      throw std::invalid_argument("Invalid master displacement feedforward input");
    if(seen_&&(time<time_||time-time_>max_gap+1e-12||direction!=direction_||
       (time==time_&&(qa!=qa_||contact_weight!=weight_))))
      throw std::invalid_argument("Discontinuous master displacement input");
    if(seen_&&time==time_)return last_;
    auto next=*this;
    next.advance(time,qa,contact_weight,direction);
    for(double x:{next.last_.output,next.last_.filtered,next.last_.target,next.last_.displacement})
      if(!std::isfinite(x))throw std::invalid_argument("Master displacement overflow");
    *this=next;return last_;
  }
  void reset(){*this=MasterDisplacementFeedforward();}
  Step state()const{return last_;}
  double time()const{return time_;}

 private:
  struct Point {double time{},position{};};
  const Point& at(std::size_t i)const{return history_[(head_+i)%capacity];}
  void advance(double time,double qa,double weight,int direction) {
    const double dt=seen_?time-time_:0.;
    // Propagate the previously known target, never retroactively apply a new
    // position observation to the preceding interval.
    filtered_+=(target_-filtered_)*(-std::expm1(-dt/tau));
    Step step;target_=0.;
    if(weight>0.) {
      head_=count_=0; // No A motion permission carried across a contact region.
      if(weight==1.)filtered_=0.;
    } else {
      const double reference=time-horizon;
      while(count_>1&&at(1).time<=reference){head_=(head_+1)%capacity;--count_;}
      if(count_==capacity)throw std::invalid_argument("Master history capacity exceeded");
      history_[(head_+count_)%capacity]={time,qa};++count_;
      if(count_>=2&&at(0).time<=reference) {
        const auto& left=at(0);const auto& right=at(1);
        const double fraction=(reference-left.time)/(right.time-left.time);
        if(fraction<0||fraction>1)throw std::invalid_argument("Invalid history bracket");
        const double old=left.position+fraction*(right.position-left.position);
        const double delta=qa-old;
        if(!std::isfinite(delta))throw std::invalid_argument("Master displacement overflow");
        const double resolved=std::copysign(std::max(0.,std::abs(delta)-bin),delta);
        target_=direction*limit*std::tanh(resolved/scale);
        step.displacement=delta;step.history_ready=true;
      }
    }
    step.target=target_;step.filtered=filtered_;step.output=(1.-weight)*filtered_;
    last_=step;seen_=true;time_=time;qa_=qa;weight_=weight;direction_=direction;
  }
  std::array<Point,capacity> history_{};
  std::size_t head_{},count_{};
  bool seen_{};int direction_{1};
  double time_{},qa_{},weight_{},filtered_{},target_{};
  Step last_{};
};
} // namespace surface_research
