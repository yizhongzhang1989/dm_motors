// Read-only A/C output81 ingress. No motor publishers, services, or register reads.
// The original serialized observation is preserved, including parser RX time.
// This clock is callback arrival, not a device timestamp. IPC overflow is fatal.
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <dm_motor_interfaces/msg/motor_output_position_observation.hpp>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <fcntl.h>
#include <unistd.h>
#include <sys/prctl.h>
#include <signal.h>
namespace {
using Observation=dm_motor_interfaces::msg::MotorOutputPositionObservation;
struct Header { std::uint32_t magic, size, axis, version; std::uint64_t sequence, callback_ns; };
static_assert(sizeof(Header)==32,"IPC wire layout");
constexpr std::size_t capacity=4096;
std::uint64_t now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
}
int main(int argc,char** argv) {
  try {
    if(argc!=3 || std::string(argv[1])!="--parent")return 2;
    const auto parent=std::stol(argv[2]);
    if(prctl(PR_SET_PDEATHSIG,SIGTERM)!=0 || getppid()!=parent)return 3;
    const auto flags=fcntl(STDOUT_FILENO,F_GETFL);
    if(flags<0 || fpathconf(STDOUT_FILENO,_PC_PIPE_BUF)<static_cast<long>(capacity) ||
       fcntl(STDOUT_FILENO,F_SETFL,flags|O_NONBLOCK)<0)return 4;
    signal(SIGPIPE,SIG_IGN);
    rclcpp::init(0,nullptr);
    auto options=rclcpp::NodeOptions().enable_rosout(false).start_parameter_services(false)
      .start_parameter_event_publisher(false);
    auto node=std::make_shared<rclcpp::Node>("output81_ingress_"+std::to_string(getpid()),options);
    std::uint64_t sequence=0;
    rclcpp::Serialization<Observation> serializer;
    std::array<rclcpp::Subscription<Observation>::SharedPtr,2> subscriptions;
    for(std::size_t i=0;i<subscriptions.size();++i) {
      const unsigned axis=i==0?1:3;
      subscriptions[i]=node->create_subscription<Observation>(
        "/motor_"+std::to_string(axis)+"/output_position_observation",
        rclcpp::QoS(4096).best_effort().durability_volatile(),[&,axis](const Observation& message){
          const auto arrival=now_ns();
          if(message.motor_id!=axis || sequence==UINT64_MAX)
            throw std::runtime_error("observation axis/sequence invalid");
          rclcpp::SerializedMessage serialized;
          serializer.serialize_message(&message,&serialized);
          const auto& raw=serialized.get_rcl_serialized_message();
          if(raw.buffer_length==0 || raw.buffer_length>capacity-sizeof(Header))
            throw std::runtime_error("serialized observation exceeds bounded IPC");
          Header header{0x31384f43u,static_cast<std::uint32_t>(raw.buffer_length),axis,1,++sequence,arrival};
          std::array<unsigned char,capacity> record{};
          std::memcpy(record.data(),&header,sizeof(header));
          std::memcpy(record.data()+sizeof(header),raw.buffer,raw.buffer_length);
          const auto size=sizeof(header)+raw.buffer_length;
          // Atomic nonblocking pipe write; no retry, no silently discarded sample.
          if(write(STDOUT_FILENO,record.data(),size)!=static_cast<ssize_t>(size))
            throw std::runtime_error("observation IPC closed or overflowed");
        });
    }
    // Prospective trials must budget the complete child lifecycle within 90 s.
    auto timer=node->create_wall_timer(std::chrono::seconds(90),[]{
      throw std::runtime_error("bounded observation lifetime expired");
    });
    rclcpp::spin(node);timer.reset();subscriptions={};node.reset();
    if(rclcpp::ok())rclcpp::shutdown();
    return 0;
  } catch(const std::exception& error) {
    std::fprintf(stderr,"output81 ingress: %s\n",error.what());
    if(rclcpp::ok())rclcpp::shutdown();
    return 5;
  }
}
