#pragma once
#include "master_position_loading_reference.hpp"
#include <can_bus/msg/frame.hpp>
#include <can_bus/msg/status.hpp>
#include <dm_motor_interfaces/msg/motor_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <memory>
#include <optional>
#include <vector>
#include <sstream>
#include <std_msgs/msg/string.hpp>

namespace surface_research {
// Private-domain adapter only. A live independent selected-target witness
// channel and parent/monitor integration are still required before hardware.
class MasterPositionDynamicAdapter {
  using Frame=can_bus::msg::Frame;
  using State=dm_motor_interfaces::msg::MotorState;
  using Bus=can_bus::msg::Status;
  using Reference=MasterPositionLoadingReference;
 public:
  MasterPositionDynamicAdapter(rclcpp::Node::SharedPtr node,std::string prefix,
      uint64_t epoch,std::string token,std::string source,std::string trace, std::string c_source, std::string c_token, std::string plan_sha)
      : prefix_(std::move(prefix)),token_(std::move(token)),source_(std::move(source)),
        trace_(std::move(trace)),c_source_(std::move(c_source)),c_token_(std::move(c_token)),plan_sha_(std::move(plan_sha)),epoch_(epoch) {
    witness_=node->create_publisher<std_msgs::msg::String>(prefix_+"/"+c_source_+"/master_reference",rclcpp::QoS(64).reliable());
    rows_.reserve(13001);
    feedback_sub_=node->create_subscription<Frame>(prefix_+"/can/clients/"+token_+"/rx",
      rclcpp::QoS(8).best_effort(),[this](Frame::ConstSharedPtr f){accept(*f);});
    state_sub_=node->create_subscription<State>(prefix_+"/motor_1/state",
      rclcpp::QoS(1).best_effort(),[this](State::ConstSharedPtr s){state_=s;state_at_=ns();});
  }
  void begin(uint64_t start,double origin,Bus::ConstSharedPtr bus,uint64_t first_sequence) {
    check(bus);
    // begin's caller captures the clock after draining; do not backdate a sample.
    if(!feedback_ || feedback_->delivered_ns>start)
      throw std::runtime_error("master reference entry delivered after GO clock");
    entry_=*feedback_;start_=start;origin_=origin;
    reference_=std::make_unique<Reference>(true,start,epoch_,token_,entry_,origin);
    first_sequence_=first_sequence;
    std::ostringstream out;out<<std::setprecision(17)<<metadata("entry")
      <<",\"start\":"<<start_<<",\"first_sequence\":"<<first_sequence_
      <<",\"origin\":"<<origin_<<",\"rx\":"<<entry_.received_ns
      <<",\"delivery\":"<<entry_.delivered_ns<<",\"hex\":\""<<hex(entry_)<<"\"}";
    send(out.str());
  }
  void prepare(Bus::ConstSharedPtr bus) { drain();check(bus); }
  double update(double planned,double elapsed,Bus::ConstSharedPtr bus,size_t plan_index) {
    drain();check(bus);
    if(!reference_ || !feedback_ || rows_.size()>=13001)
      throw std::runtime_error("master reference unavailable or trace capacity");
    const auto now=ns();const auto a=*feedback_;
    const auto d=reference_->update(now,planned,a);
    rows_.push_back({now,a,planned,elapsed,d,0,0.,0.,plan_index});
    return d.position;
  }
  bool ready() const {return witness_->get_subscription_count()>=2;}
  void witness(uint64_t sequence,int64_t stamp_ns) {
    if(rows_.empty() || sequence!=first_sequence_+rows_.size()-1)
      throw std::runtime_error("master reference witness sequence");
    const auto& r=rows_.back();
    std::ostringstream out;out<<std::setprecision(17)<<metadata("decision")
      <<",\"sequence\":"<<sequence<<",\"previous\":"<<sequence-1
      <<",\"stamp_ns\":"<<stamp_ns<<",\"now\":"<<r.now
      <<",\"rx\":"<<r.a.received_ns<<",\"delivery\":"<<r.a.delivered_ns
      <<",\"hex\":\""<<hex(r.a)<<"\",\"planned\":"<<r.planned
      <<",\"elapsed\":"<<r.elapsed<<",\"index\":"<<r.index
      <<",\"reference_a\":"<<r.d.reference_a<<",\"error\":"<<r.d.error
      <<",\"correction\":"<<r.d.correction<<",\"position\":"<<r.d.position<<"}";
    send(out.str());
  }
  void before_publish(Bus::ConstSharedPtr bus) {
    check(bus);const auto now=ns();
    if(rows_.empty() || rows_.back().a.delivered_ns>now || now-rows_.back().a.received_ns>=Reference::age_limit_ns)
      throw std::runtime_error("master reference selected A stale before publication");
    if(now<start_ || now-start_>=Reference::duration_ns)
      throw std::runtime_error("master reference publication after fixed endpoint");
  }
  void committed(uint64_t sequence,double before,double after) {
    if(rows_.empty() || rows_.back().sequence) throw std::runtime_error("master reference commit sequence");
    auto& r=rows_.back();r.sequence=sequence;r.before=before;r.after=after;
  }
  void withdraw() { if(reference_) reference_->withdraw(); }
  void save() const {
    std::ofstream f(trace_);f<<std::setprecision(17);
    f<<"{\"type\":\"entry\",\"start\":"<<start_<<",\"epoch\":"<<epoch_
      <<",\"origin\":"<<origin_<<",\"rx\":"<<entry_.received_ns
      <<",\"delivery\":"<<entry_.delivered_ns<<",\"hex\":\""<<hex(entry_)<<"\"}\n";
    for(const auto& r:rows_) {
      f<<"{\"type\":\"decision\",\"now\":"<<r.now<<",\"epoch\":"<<r.a.epoch
        <<",\"rx\":"<<r.a.received_ns<<",\"delivery\":"<<r.a.delivered_ns
        <<",\"hex\":\""<<hex(r.a)<<"\",\"planned\":"<<r.planned<<",\"elapsed\":"<<r.elapsed
        <<",\"reference_a\":"<<r.d.reference_a<<",\"error\":"<<r.d.error
        <<",\"correction\":"<<r.d.correction<<",\"position\":"<<r.d.position
        <<",\"sequence\":"<<r.sequence<<",\"before\":"<<r.before<<",\"after\":"<<r.after<<"}\n";
    }
    if(!f) throw std::runtime_error("master reference trace write failed");
  }
 private:
  std::string metadata(const char* type) const {
    std::ostringstream out;
    out<<"{\"schema\":1,\"type\":\""<<type<<"\",\"source\":\""<<c_source_
      <<"\",\"epoch\":"<<epoch_<<",\"a_token\":\""<<token_<<"\",\"c_token\":\""<<c_token_
      <<"\",\"plan_sha\":\""<<plan_sha_<<"\",\"algorithm_sha\":\""<<master_position_loading_reference_hpp_SHA256<<"\"";
    return out.str();
  }
  void send(const std::string& text) {
    if(text.size()>2048)throw std::runtime_error("master reference witness size");
    std_msgs::msg::String message;message.data=text;witness_->publish(message);
  }
  static uint64_t ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  static std::string hex(const MasterRawSample& s) {
    const char* digits="0123456789abcdef";std::string h(16,'0');
    for(unsigned i=0;i<8;++i){h[2*i]=digits[s.bytes[i]>>4];h[2*i+1]=digits[s.bytes[i]&15];}
    return h;
  }
  void accept(const Frame& f) {
    try {
      if(f.can_id || f.channel || f.extended || f.rtr || f.error || f.fd || f.brs ||
          f.length!=8 || f.data.size()!=8 || (f.data[0]&15)!=1 || (f.data[0]>>4)>1)
        throw std::runtime_error("master reference A frame boundary");
      if(f.data[0]==1 && f.data[1]==0 && (f.data[2]==0x33 || f.data[2]==0x55 || f.data[2]==0xaa))return;
      if(!f.received_steady || (feedback_ && f.received_steady<=feedback_->received_ns))
        throw std::runtime_error("master reference A receive chronology");
      MasterRawSample s{epoch_,f.received_steady,ns(),token_,{}};
      std::copy(f.data.begin(),f.data.end(),s.bytes.begin());feedback_=s;
    } catch(const std::exception& e) {fault_=e.what();}
  }
  void drain() {
    Frame f;rclcpp::MessageInfo info;
    for(unsigned i=0;i<8;++i){if(!feedback_sub_->take(f,info))break;accept(f);if(!fault_.empty())break;}
  }
  void check(Bus::ConstSharedPtr bus) const {
    const auto now=ns();
    if(!fault_.empty())throw std::runtime_error(fault_);
    if(!bus || bus->epoch!=epoch_ || !bus->ready || !bus->endpoint_ready ||
        !bus->group_faults.empty() || std::any_of(bus->client_faults.begin(),bus->client_faults.end(),[](bool v){return v;}))
      throw std::runtime_error("master reference A broker boundary");
    const auto name=prefix_+"/motor_1/motor_controller";
    auto it=std::find(bus->client_names.begin(),bus->client_names.end(),name);
    const auto i=std::distance(bus->client_names.begin(),it);
    if(it==bus->client_names.end() || size_t(i)>=bus->client_tokens.size() || bus->client_tokens[i]!=token_)
      throw std::runtime_error("master reference A route token mismatch");
    if(!state_ || now<state_at_ || now-state_at_>=100000000 || !state_->simulated ||
        state_->motor_id!=1 || state_->master_id!=0 || state_->mode!=1 || state_->direction!=1 ||
        state_->pmax!=12.5 || state_->vmax!=50 || state_->tmax!=10 || !state_->ready ||
        state_->host_fault || state_->device_fault || !state_->absolute_position_valid ||
        !state_->control_owner.empty() || state_->task_active || state_->active_source!=source_ ||
        state_->status!=1 || !state_->target_active ||
        std::max(state_->mos_temperature,state_->rotor_temperature)>=48)
      throw std::runtime_error("master reference A state/lifecycle boundary");
  }
  struct Row {
    uint64_t now;MasterRawSample a;double planned,elapsed;Reference::Decision d;
    uint64_t sequence;double before,after;size_t index;
  };
  std::string prefix_,token_,source_,trace_,c_source_,c_token_,plan_sha_,fault_;
  uint64_t epoch_,state_at_{},start_{},first_sequence_{};
  double origin_{};
  std::optional<MasterRawSample> feedback_;
  MasterRawSample entry_;
  State::ConstSharedPtr state_;
  std::unique_ptr<Reference> reference_;
  std::vector<Row> rows_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr witness_;
  rclcpp::Subscription<Frame>::SharedPtr feedback_sub_;
  rclcpp::Subscription<State>::SharedPtr state_sub_;
};
} // namespace surface_research
