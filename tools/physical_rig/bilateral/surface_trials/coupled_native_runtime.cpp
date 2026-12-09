// Private ROS209 real-time dynamics fixture. Every reply is a device-model result.
#include "dm_motor_control/simulation/model.hpp"
#include "onset_coupled_step.hpp"
#include <can_bus/msg/frame.hpp>
#include <rclcpp/rclcpp.hpp>
#include <array>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <tuple>
#include <memory>
#include <queue>
#include <sstream>
#include <stdexcept>
using namespace dm_motor;
using namespace dm_motor::simulation;
using Wire=can_bus::msg::Frame;
static uint64_t ns_now(){return uint64_t(steady_seconds()*1e9);}
static std::string hex(const Frame &f){std::ostringstream s;s<<std::hex<<std::setfill('0');for(unsigned i=0;i<f.length;++i)s<<std::setw(2)<<unsigned(f.data[i]);return s.str();}
class CoupledSimulator final:public rclcpp::Node {
 public:
  CoupledSimulator():Node("coupled_motor_simulator") {
    if(!std::getenv("ROS_DOMAIN_ID")||std::string(std::getenv("ROS_DOMAIN_ID"))!="209")throw std::runtime_error("Private ROS209 only");
    if(declare_parameter<bool>("private_ac_kinematic_feedback",false))throw std::runtime_error("Prescribed kinematic feedback is forbidden");
    const auto bus=declare_parameter<std::string>("can_bus_namespace","");
    if(bus.rfind("/dwell_relative_private418_",0)!=0)throw std::runtime_error("Isolated private namespace required");
    const auto model=declare_parameter<std::string>("model_file","");
    const auto document=YAML::LoadFile(model);
    friction_=declare_parameter<std::string>("friction","original");
    const int phase=declare_parameter<int>("coupling_phase",0);
    rate_=declare_parameter<int>("integration_rate",32000);
    delay_=declare_parameter<double>("application_delay",.003);
    if((friction_!="original"&&friction_!="zero")||std::abs(phase)>1||(rate_!=32000&&rate_!=64000)||delay_!=.003)
      throw std::invalid_argument("Declared prior, phase,32/64kHz and3ms delay only");
    h_=1./rate_;
    std::array<DeviceParameters,2> ps;
    for(unsigned i=0;i<2;++i) {
      const unsigned id=i?3:1;auto &p=ps[i];
      p=device_parameters(motor_model_values(document,"motor_"+std::to_string(id)));
      p.motor.id=id;p.motor.master=0;p.motor.mode=Mode::Mit;p.integration_step=h_;
      const auto key="motors.motor_"+std::to_string(id)+".initial_position";
      origin_[i]=p.physics.initial_position=declare_parameter<double>(key,i?11.245576858520508:2.934192419052124);
      p.physics.initial_velocity=0;
      if(friction_=="zero")p.physics.coulomb_friction=p.physics.static_friction=p.physics.viscous_friction=0;
      if(!p.persistence_file.empty()||p.encoder_sample_period!=0||p.encoder_noise_stddev!=0||p.physics.gravity_torque!=0||p.physics.load_torque!=0)
        throw std::runtime_error("Unsupported prior; persistence, sampled/noisy encoder or gravity/load");
    }
    pair_=std::make_unique<std::array<VirtualMotor,2>>(std::array<VirtualMotor,2>{VirtualMotor(ps[0]),VirtualMotor(ps[1])});
    DeviceParameters bp;bp.motor.id=2;bp.motor.master=0;bp.motor.mode=Mode::Mit;bp.motor.mapping={12.5,50,10};bp.integration_step=h_;
    bp.physics.initial_position=declare_parameter<double>("motors.motor_2.initial_position",-334.31500244140625);
    b_=std::make_unique<VirtualMotor>(bp);
    link_.stiffness=document["couplings"]["ac"]["stiffness"].as<double>();
    link_.damping=document["couplings"]["ac"]["damping"].as<double>();
    link_.half_gap=document["couplings"]["ac"]["half_gap"].as<double>();
    link_.offset=origin_[0]+origin_[1]+phase*link_.half_gap;link_.validate();
    out_=declare_parameter<std::string>("simulation_record_directory","");
    if(out_.empty()||!std::filesystem::create_directory(out_))throw std::runtime_error("Fresh evidence directory required");
    inputs_.open(out_/"inputs.csv");applied_.open(out_/"applied.csv");rx_.open(out_/"rx.csv");trace_.open(out_/"state.csv");
    for(auto*f:{&inputs_,&applied_,&rx_,&trace_})*f<<std::setprecision(17);
    inputs_<<"sequence,received_host_ns,device_time,due_step,can_id,data\n";
    applied_<<"sequence,device_time,host_ns,can_id,data\n";
    rx_<<"sequence,device_time,host_ns,can_id,data\n";
    trace_<<"device_time,host_ns,a_q,a_v,a_tau,c_q,c_v,c_tau,a_status,c_status,link_work_residual\n";
    publisher_=create_publisher<Wire>(bus+"/wire_rx",rclcpp::QoS(512).reliable());
    start_ns_=ns_now();record_state();
    subscription_=create_subscription<Wire>(bus+"/wire_tx",rclcpp::QoS(512).reliable(),[this](const Wire&m){
      if(m.extended||m.rtr||m.error||m.fd||m.brs||m.channel||m.can_id>0x7ff||m.length!=8||m.data.size()!=8)
        throw std::runtime_error("Private classic-CAN8-byte fixture envelope");
      const auto received=ns_now();advance_to(received);
      Frame f;f.id=m.can_id;f.length=8;std::copy(m.data.begin(),m.data.end(),f.data.begin());
      const bool control=f.id!=0x7ff;
      const auto due=control?uint64_t(std::ceil((received-start_ns_)*1e-9*rate_+delay_*rate_)):step_;
      const auto sequence=++sequence_;
      inputs_<<sequence<<','<<received<<','<<seconds()<<','<<due<<','<<f.id<<','<<hex(f)<<'\n';
      pending_.push({due,sequence,f});if(pending_.size()>512)throw std::runtime_error("Bounded application queue overflow");
      apply_due();
    });
    timer_=create_wall_timer(std::chrono::microseconds(250),[this]{advance_to(ns_now());});
  }
  void completed(bool ok){runtime_completed_=ok;}
  ~CoupledSimulator(){
    if(out_.empty())return;
    if(trace_)record_state();
    std::ofstream s(out_/"SUMMARY.json");s<<std::setprecision(17);
    s<<"{\"recording_closed\":true,\"runtime_completed\":"<<(runtime_completed_?"true":"false")<<",\"integration_rate\":"<<rate_<<",\"steps\":"<<step_<<",\"device_time\":"<<seconds()
      <<",\"start_host_ns\":"<<start_ns_<<",\"command_delay_s\":"<<delay_<<",\"maximum_command_quantization_s\":"<<h_
      <<",\"inputs\":"<<sequence_<<",\"applied\":"<<applied_count_<<",\"pending\":"<<pending_.size()
      <<",\"physical_guard_passed\":"<<(first_violation_<0?"true":"false")<<",\"first_physical_violation_time\":"<<first_violation_
      <<",\"max_travel\":["<<max_q_[0]<<','<<max_q_[1]<<"],\"max_velocity\":["<<max_v_[0]<<','<<max_v_[1]
      <<"],\"max_torque\":["<<max_t_[0]<<','<<max_t_[1]<<"],\"origin\":["<<origin_[0]<<','<<origin_[1]
      <<"],\"maximum_coupling_work_residual\":"<<max_work_<<",\"maximum_advance_wall_ms\":"<<max_advance_ms_
      <<",\"maximum_application_lateness_ms\":"<<max_apply_late_ms_<<",\"scope\":\"Conditional real-time coupled dynamics; internal estimator priors and3ms application assumption; no hardware admission\"}\n";
  }
 private:
  struct Pending {uint64_t due,sequence;Frame frame;};
  struct Later {bool operator()(const Pending&a,const Pending&b)const{return std::tie(a.due,a.sequence)>std::tie(b.due,b.sequence);}};
  std::priority_queue<Pending,std::vector<Pending>,Later>pending_;
  void apply_due(){
    while(!pending_.empty()&&pending_.top().due<=step_) {
      const auto item=pending_.top();pending_.pop();const auto applied_ns=ns_now();
      max_apply_late_ms_=std::max(max_apply_late_ms_,(double(applied_ns-start_ns_)*1e-9-item.due*h_)*1e3);
      applied_<<item.sequence<<','<<seconds()<<','<<applied_ns<<','<<item.frame.id<<','<<hex(item.frame)<<'\n';++applied_count_;
      for(auto*m:{&(*pair_)[0],b_.get(),&(*pair_)[1]})for(const auto &f:m->receive(item.frame,seconds())) {
        Wire reply;reply.header.stamp=now();reply.can_id=f.id;reply.length=f.length;
        reply.data.assign(f.data.begin(),f.data.begin()+f.length);
        rx_<<item.sequence<<','<<seconds()<<','<<ns_now()<<','<<f.id<<','<<hex(f)<<'\n';publisher_->publish(reply);
      }
    }
  }
  void advance_to(uint64_t now) {
    if(now<start_ns_)throw std::runtime_error("Monotonic clock regressed");
    const uint64_t target=(now-start_ns_)*uint64_t(rate_)/1000000000ULL;
    if(target<step_||target-step_>uint64_t(rate_)/10)throw std::runtime_error("Simulator behind over100ms; no extrapolation or fabricated fresh reply");
    const auto begun=ns_now();
    while(step_<target) {
      apply_due();const auto end=(step_+1)*h_;
      auto result=surface_research::coupled_step(*pair_,link_,seconds(),end);b_->advance(end);++step_;
      max_work_=std::max(max_work_,std::abs(result.work_residual));
      for(unsigned i=0;i<2;++i) {
        const auto &s=(*pair_)[i].state();
        max_q_[i]=std::max(max_q_[i],std::abs(s.position-origin_[i]));
        max_v_[i]=std::max(max_v_[i],std::abs(s.velocity));max_t_[i]=std::max(max_t_[i],std::abs(s.motor_torque));
        if(first_violation_<0 && (max_q_[i]>.015||max_v_[i]>.1||max_t_[i]>.8))first_violation_=seconds();
      }
      if(step_%uint64_t(rate_/500)==0)record_state();
    }
    apply_due();max_advance_ms_=std::max(max_advance_ms_,(ns_now()-begun)*1e-6);
  }
  double seconds()const{return step_*h_;}
  void record_state(){const auto&a=(*pair_)[0].state();const auto&c=(*pair_)[1].state();
    trace_<<seconds()<<','<<ns_now()<<','<<a.position-origin_[0]<<','<<a.velocity<<','<<a.motor_torque<<','
      <<c.position-origin_[1]<<','<<c.velocity<<','<<c.motor_torque<<','<<unsigned((*pair_)[0].status())<<','<<unsigned((*pair_)[1].status())<<','<<max_work_<<'\n';}
  std::unique_ptr<std::array<VirtualMotor,2>>pair_;std::unique_ptr<VirtualMotor>b_;three_motor_rig::Coupling link_;
  std::array<double,2>origin_{},max_q_{},max_v_{},max_t_{};
  std::filesystem::path out_;std::ofstream inputs_,applied_,rx_,trace_;std::string friction_;
  bool runtime_completed_{false};
  int rate_{};double h_{},delay_{},first_violation_{-1},max_work_{},max_advance_ms_{},max_apply_late_ms_{};
  uint64_t start_ns_{},step_{},sequence_{},applied_count_{};
  rclcpp::Publisher<Wire>::SharedPtr publisher_;rclcpp::Subscription<Wire>::SharedPtr subscription_;rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char**argv){rclcpp::init(argc,argv);int result=0;std::shared_ptr<CoupledSimulator> node;try{node=std::make_shared<CoupledSimulator>();rclcpp::spin(node);node->completed(true);}catch(const std::exception&e){std::cerr<<e.what()<<'\n';result=1;}node.reset();rclcpp::shutdown();return result;}
