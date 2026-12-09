// Synthetic full-rate acquisition load. Domain214/localhost only; no hardware.
#include <rclcpp/rclcpp.hpp>
#include <can_bus/msg/frame.hpp>
#include <can_bus/msg/status.hpp>
#include <can_bus/msg/tx_frame.hpp>
#include <dm_motor_interfaces/msg/motor_feedback.hpp>
#include <dm_motor_interfaces/msg/motor_state.hpp>
#include <dm_motor_interfaces/msg/motor_setpoint.hpp>
#include <dm_motor_interfaces/msg/bilateral_state.hpp>
#include <dm_motor_interfaces/msg/motor_position_observation.hpp>
#include <dm_motor_interfaces/msg/motor_output_position_observation.hpp>
#include <dm_motor_interfaces/msg/motor_reply.hpp>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <unistd.h>
#include <sys/prctl.h>
#include <signal.h>

namespace d = dm_motor_interfaces::msg;
using Clock = std::chrono::steady_clock;
const std::string ab="bilateral_private_record105", cs="identify_private_C_record105";
const std::string fqn="/research_ordinary_k20_001/bilateral_control";
template<class T> using Pub=typename rclcpp::Publisher<T>::SharedPtr;
std::string env(const char *key) { const auto p=std::getenv(key);return p?p:""; }
uint64_t ns() {return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();}

int main(int argc,char **argv) {
 try {
  if(argc!=5 || std::string(argv[1])!="--parent" || std::string(argv[3])!="--expected" ||
     env("ROS_DOMAIN_ID")!="214" || env("ROS_LOCALHOST_ONLY")!="1" || !env("LD_PRELOAD").empty())return 2;
  const auto parent=std::stol(argv[2]);
  if(prctl(PR_SET_PDEATHSIG,SIGTERM)!=0 || getppid()!=parent)return 3;
  std::ofstream expected(argv[4]);if(!expected)return 4;
  expected<<"cycle,acquired_ns,load,native\n";
  rclcpp::init(0,nullptr);
  auto options=rclcpp::NodeOptions().enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false);
  auto node=std::make_shared<rclcpp::Node>("ab_private_recording_load105",options);
  auto qos=rclcpp::QoS(4096).reliable().durability_volatile();
  std::array<Pub<d::MotorFeedback>,3> feedback;
  std::array<Pub<d::MotorState>,3> states;
  std::array<Pub<d::MotorSetpoint>,3> targets;
  std::array<Pub<d::MotorPositionObservation>,3> positions;
  for(int i=0;i<3;i++) {
   auto prefix="/motor_"+std::to_string(i+1);
   feedback[i]=node->create_publisher<d::MotorFeedback>(prefix+"/feedback",qos);
   states[i]=node->create_publisher<d::MotorState>(prefix+"/state",qos);
   targets[i]=node->create_publisher<d::MotorSetpoint>(prefix+(i==2?"/target":"/setpoint"),qos);
   positions[i]=node->create_publisher<d::MotorPositionObservation>(prefix+"/position_observation",qos);
  }
  auto output=node->create_publisher<d::MotorOutputPositionObservation>("/motor_2/output_position_observation",qos);
  auto reply=node->create_publisher<d::MotorReply>("/motor_3/control_result",qos);
  auto research=node->create_publisher<d::BilateralState>(fqn+"/state",qos);
  auto original=node->create_publisher<d::BilateralState>("/bilateral_control/state",qos);
  auto bus=node->create_publisher<can_bus::msg::Status>("/can/main/status",qos);
  auto rx=node->create_publisher<can_bus::msg::Frame>("/can/main/rx",qos);
  auto tx=node->create_publisher<can_bus::msg::Frame>("/can/main/tx_observed",qos);
  auto submissions=node->create_publisher<can_bus::msg::TxFrame>("/can/main/tx",qos);
  const std::array<double,3> q{6.223236560821533,-334.29512971210136,7.959645748138428};
  const auto boot=Clock::now();uint64_t sequence=0,frame_sequence=0,completed=0;double worst=0.;
  std::cout<<"{\"type\":\"LOAD_READY\"}"<<std::endl;
  for(uint64_t cycle=1;cycle<=21000 && rclcpp::ok();cycle++) {
   auto due=boot+std::chrono::microseconds(2000*cycle);std::this_thread::sleep_until(due);
   const auto acquired=ns();const auto stamp=node->now();
   completed=cycle;
   worst=std::max(worst,std::chrono::duration<double>(Clock::now()-due).count());
   const bool load=cycle>=2000 && cycle<17500,native=cycle%4==0;
   if(load)sequence++;
   expected<<cycle<<','<<acquired<<','<<load<<','<<native<<'\n';
   uint64_t tx_time=acquired+10,rx_time=acquired+10;
   auto send_raw=[&](Pub<can_bus::msg::Frame> pub,can_bus::msg::Frame frame,bool is_tx,int priority=0) {
    frame.header.stamp=stamp;pub->publish(frame);
    if(is_tx) {
     can_bus::msg::TxFrame submit;submit.epoch=214;submit.sequence=++frame_sequence;submit.priority=priority;
     submit.token="private_readonly";submit.sent_steady=frame.received_steady;submit.frame=frame;submissions->publish(submit);
    }
   };
   for(int i=0;i<3;i++) {
    const uint64_t compact_time=rx_time++; const double native_q=std::fmod(q[i]+337.5,25.)-12.5;
    const auto code=static_cast<uint16_t>(std::llround((native_q+12.5)*65535/25));
    d::MotorFeedback f;f.motor_id=i+1;f.feedback_count=cycle;f.receive_time=compact_time*1e-9;
    f.position=q[i];f.absolute_position=q[i];f.native_position=native_q;f.absolute_position_valid=true;
    f.mos_temperature=23;f.rotor_temperature=22;feedback[i]->publish(f);
    d::MotorState s;s.header.stamp=stamp;s.motor_id=i+1;s.mode=1;s.simulated=true;s.ready=true;
    s.output_inhibited=true;s.feedback_fresh=true;s.feedback_receive_time=f.receive_time;s.feedback_count=cycle;
    s.direction=1.;s.pmax=12.5;s.vmax=50.;s.tmax=10.;s.position=q[i];s.native_position=native_q;
    s.absolute_position=q[i];s.absolute_position_valid=true;s.mos_temperature=23;s.rotor_temperature=22;
    s.name="private_full_rate_axis";
    states[i]->publish(s);
    can_bus::msg::Frame compact;compact.can_id=0;compact.received_steady=compact_time;compact.length=8;
    compact.data={static_cast<uint8_t>(i+1),static_cast<uint8_t>(code>>8),static_cast<uint8_t>(code),0x7f,0xf7,0xff,23,22};
    send_raw(rx,compact,false);
    can_bus::msg::Frame command;command.can_id=i+1;command.received_steady=tx_time++;command.length=8;
    command.data={0x7f,0xff,0x7f,0xf0,0,0,0x07,0xff};send_raw(tx,command,true);
    if(load) {
     d::MotorSetpoint t;t.header.stamp=stamp;t.client_id=i==2?cs:ab;t.sequence=sequence;t.request_id=sequence;t.valid_for=.05;
     targets[i]->publish(t);
    }
    if(native) {
     can_bus::msg::Frame request;request.can_id=0x7ff;request.received_steady=tx_time++;request.length=8;
     request.data={static_cast<uint8_t>(i+1),0,0x33,static_cast<uint8_t>(i==1?81:80),0,0,0,0};send_raw(tx,request,true,3);
     can_bus::msg::Frame response=request;response.can_id=0;response.received_steady=rx_time++;send_raw(rx,response,false);
     d::MotorPositionObservation p;p.header.stamp=stamp;p.state=1;p.valid=true;p.source_id=i==2?cs:ab;p.motor_id=i+1;
     p.observation_id=cycle/4;p.observation_epoch=1;p.bus_epoch=214;p.profile="j4310_v12";p.direction=1.;
     p.mapping_p=12.5;p.mapping_v=50.;p.mapping_t=10.;p.native_position=native_q;
     p.requested_steady=acquired;p.tx_steady=request.received_steady;p.rx_steady=response.received_steady;
     p.completed_steady=acquired+100;p.completed_count=cycle/4;
     if(i!=1)positions[i]->publish(p);
     else {
      d::MotorOutputPositionObservation o;o.header=p.header;o.state=1;o.valid=true;o.source_id=ab;o.motor_id=2;
      o.register_address=81;o.sensor="output_encoder";o.observation_id=p.observation_id;o.observation_epoch=1;o.bus_epoch=214;
      o.profile=p.profile;o.direction=1.;o.mapping_p=12.5;o.mapping_v=50.;o.mapping_t=10.;
      const float qf=static_cast<float>(q[i]);std::memcpy(&o.raw_value,&qf,sizeof(qf));o.output_position=qf;
      o.requested_steady=p.requested_steady;o.tx_steady=p.tx_steady;o.rx_steady=p.rx_steady;
      o.completed_steady=p.completed_steady;o.completed_count=p.completed_count;output->publish(o);
     }
    }
   }
   if(load) {d::MotorReply r;r.header.stamp=stamp;r.client_id=cs;r.request_id=sequence;r.success=true;r.kind=1;
    r.message="Synthetic target accepted; private acquisition load only";reply->publish(r);}
   if(cycle%10==0) {
    d::BilateralState b;b.header.stamp=stamp;b.controller_source=ab;b.stop_confirmed=true;b.motor_a="/motor_1";b.motor_b="/motor_2";
    research->publish(b);b.controller_source="bilateral_b38c17e24969a0fc";b.command_count=10637;original->publish(b);
   }
   if(cycle%25==0) {
    can_bus::msg::Status s;s.header.stamp=stamp;s.epoch=214;s.ready=true;s.endpoint_ready=true;s.clients=3;
    s.client_names={"a","b","c"};s.client_tokens={"1","2","3"};s.client_faults={false,false,false};s.client_quiet={true,true,true};
    s.client_rx_ready={true,true,true};s.rx_count=cycle*3+cycle/4*3;s.tx_count=s.rx_count;bus->publish(s);
   }
  }
  expected.close();std::cout<<std::setprecision(12)<<"{\"type\":\"LOAD_DONE\",\"cycles\":"<<completed<<",\"worst_lateness_s\":"<<worst<<"}"<<std::endl;
  rclcpp::shutdown();return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<std::endl;return 1;}
}
