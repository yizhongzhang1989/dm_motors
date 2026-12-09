#pragma once
#include "can_bus/send_completion.hpp"
#include "can_bus/mit_tx_context.hpp"
#include <optional>
#include <limits>
namespace can_bus {
// This ledger integrates requested-minus-decoded FF over HOST SEND-RETURN
// holds. It is not device hold time, physical impulse, work, or passivity.
struct FfResidualWitness {
  uint8_t mode{}, fault{}; // mode0 pass,1 eligible MIT,2 withdrawal; fault0 good
  bool source_reset{};
  uint16_t lower_code{}, selected_code{};
  uint64_t generation{}, prepared_steady{}, prior_completed_steady{}, hold_ns{};
  double requested{}, decoded{}, preview_residual{}, residual{}, discarded{}, full_native{};
};
struct FfSendResult {SendCompletion completion;FfResidualWitness residual;};
class FfSendBoundary {
 public:
  static constexpr uint64_t maximum_hold_ns=20000000;
  static constexpr double step=20./4095., horizon=.002, torque_limit=.8;
  explicit FfSendBoundary(uint64_t epoch,int64_t axis=0):boundary_(epoch),axis_(axis) {
    if(axis<0 || axis>15)throw std::invalid_argument("FF residual axis must be0(disabled)..15");
  }
  template<class Sender,class Clock>
  FfSendResult transmit(const Dispatch& d,Sender&& sender,Clock&& clock) {
    if(!axis_)return {boundary_.transmit(d,std::forward<Sender>(sender),std::forward<Clock>(clock)),{}};
    std::optional<Plan> plan;
    try {
      auto done=boundary_.transmit_prepared(d,[&](const Dispatch& selected,uint64_t start) {
        plan=prepare(selected,start);return plan->dispatch;
      },std::forward<Sender>(sender),std::forward<Clock>(clock));
      // All strings/identity were copied before send. commit moves prepared
      // state, and records post-send faults without pretending send did not occur.
      auto witness=commit(*plan,done.completed_steady);
      return {std::move(done),witness};
    } catch(...) {
      // Sender/clock failure can have an ambiguous physical effect. Discard,
      // never retry this dispatch or repay its old residual on recovery.
      clear();throw;
    }
  }
  bool active()const{return state_.has_value();}
  double residual()const{return state_?state_->residual:0.;}
  uint64_t generation()const{return generation_;}
  uint64_t completed_count()const{return boundary_.completed_count();}
 private:
  struct State {MitTxContext context;std::string token;uint64_t epoch{},completed{};double decoded{},residual{};};
  struct Plan {Dispatch dispatch;std::optional<State> next;FfResidualWitness witness;bool same{};};
  SendCompletionBoundary boundary_;int64_t axis_;std::optional<State> state_;uint64_t generation_{};
  static double decode(unsigned code){return -10.+code*20./4095.;}
  static double seconds(uint64_t ns){return double(ns)*1e-9;}
  static constexpr double bound(){return step*(.020+horizon)+1e-12;}
  void clear(){state_.reset();++generation_;}
  bool same_source(const Dispatch& d)const {
    if(!state_)return false;
    const auto& a=state_->context;const auto& b=d.context;const auto& x=a.origin;const auto& y=b.origin;
    return state_->token==d.token && state_->epoch==d.epoch && a.motor_id==b.motor_id &&
      x.source_id==y.source_id && x.publisher_id==y.publisher_id && x.session_id==y.session_id &&
      x.lifecycle==y.lifecycle && a.mapping_p==b.mapping_p && a.mapping_v==b.mapping_v && a.mapping_t==b.mapping_t;
  }
  static bool same_request(const MitTxContext& a,const MitTxContext& b) {
    return a.position==b.position && a.velocity==b.velocity && a.kp==b.kp && a.kd==b.kd &&
      a.feedforward==b.feedforward && a.origin.source_stamp_ns==b.origin.source_stamp_ns &&
      a.origin.accepted_steady==b.origin.accepted_steady && a.origin.valid_until_steady==b.origin.valid_until_steady;
  }
  bool own_output(const Frame& f)const {
    return f.id==uint32_t(axis_) || f.id==uint32_t(axis_+0x100) ||
      f.id==uint32_t(axis_+0x200) || f.id==uint32_t(axis_+0x300);
  }
  bool own_write(const Frame& f)const {
    return f.id==0x7ff && f.length>=3 && f.data[0]==axis_ && f.data[1]==0 &&
      f.data[2]!=0x33 && f.data[2]!=0xcc;
  }
  Plan prepare(const Dispatch& d,uint64_t start)const {
    Plan p;p.dispatch=d;p.witness.prepared_steady=start;
    if(!own_output(d.frame) && !own_write(d.frame))return p;
    p.witness.mode=2;
    // Safety/maintenance/legacy/other-mode output never receives correction.
    if(d.origin!=DispatchOrigin::Submitted || d.priority!=0 || !d.active ||
       d.frame.id!=uint32_t(axis_) || !d.context.origin.present || d.context.origin.held)return p;
    const auto& c=d.context;
    auto check=inspect_mit_context(d.frame,c,start,torque_limit,maximum_hold_ns);
    if(!check.eligible)throw std::invalid_argument(check.reason);
    if(c.motor_id!=axis_ || c.mapping_t!=10. || !d.expires_steady || start>d.expires_steady)
      throw std::invalid_argument("FF residual scope/mapping/dispatch TTL");
    p.witness.mode=1;p.same=same_source(d);p.witness.source_reset=!p.same;
    p.witness.requested=c.feedforward;
    if(p.same) {
      const auto& old=*state_;
      if(start<old.completed || start-old.completed>maximum_hold_ns)
        throw std::invalid_argument("FF hold expired before send");
      if(c.origin.sequence<old.context.origin.sequence ||
        (c.origin.sequence==old.context.origin.sequence && !same_request(c,old.context)) ||
        c.origin.accepted_steady<old.context.origin.accepted_steady ||
        c.feedback_received_steady<old.context.feedback_received_steady || c.feedback_count<old.context.feedback_count)
        throw std::invalid_argument("FF source request/sample rollback");
      p.witness.preview_residual=old.residual+(old.context.feedforward-old.decoded)*seconds(start-old.completed);
      if(std::abs(p.witness.preview_residual)>bound())throw std::invalid_argument("FF preview residual bound");
    }
    const unsigned lower=((d.frame.data[6]&15u)<<8)|d.frame.data[7],upper=std::min(4095u,lower+1);
    unsigned chosen=lower;double best=std::numeric_limits<double>::infinity(),full=0;
    for(unsigned code:{lower,upper}) {
      auto f=d.frame;f.data[6]=(f.data[6]&0xf0u)|(code>>8);f.data[7]=code;
      if(std::all_of(f.data.begin(),f.data.begin()+7,[](uint8_t v){return v==255;}))continue;
      const double proposed_full=check.decoded_full_torque+decode(code)-check.decoded_feedforward;
      if(!std::isfinite(proposed_full) || std::abs(proposed_full)>torque_limit)continue;
      const double e=std::abs(p.witness.preview_residual+(c.feedforward-decode(code))*horizon);
      if(e<best){best=e;chosen=code;full=proposed_full;}
    }
    if(!std::isfinite(best))throw std::invalid_argument("No adjacent FF code passes full torque guard");
    p.witness.lower_code=lower;p.witness.selected_code=chosen;p.witness.decoded=decode(chosen);p.witness.full_native=full;
    p.dispatch.frame.data[6]=(d.frame.data[6]&0xf0u)|(chosen>>8);p.dispatch.frame.data[7]=chosen;
    p.next=State{c,d.token,d.epoch,0,decode(chosen),0};return p;
  }
  FfResidualWitness commit(Plan& p,uint64_t end) {
    auto w=p.witness;
    if(!w.mode)return w; // Reads and other motors do not end an FF hold.
    double settled=0;
    if(state_) {
      w.prior_completed_steady=state_->completed;
      // The inner completion boundary already proved monotonic send time.
      w.hold_ns=end-state_->completed;
      settled=state_->residual+(state_->context.feedforward-state_->decoded)*seconds(w.hold_ns);
    }
    if(w.mode==2){w.discarded=settled;clear();w.generation=generation_;return w;}
    if(!p.same)w.discarded=settled;
    const double residual=p.same?settled:0.;
    if(p.same && w.hold_ns>maximum_hold_ns)w.fault=1;
    else if(end>p.next->context.origin.valid_until_steady || end>p.dispatch.expires_steady)w.fault=2;
    else if(end-p.next->context.feedback_received_steady>maximum_hold_ns)w.fault=3;
    else if(!std::isfinite(residual) || std::abs(residual)>bound())w.fault=4;
    if(w.fault){w.discarded+=residual;clear();w.generation=generation_;return w;}
    p.next->completed=end;p.next->residual=residual;state_=std::move(p.next);++generation_;
    w.residual=residual;w.generation=generation_;return w;
  }
};
} // namespace can_bus
