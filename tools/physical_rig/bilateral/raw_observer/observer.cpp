// Read-only /can/main/rx subscriber. One fixed-size binary record per delivered
// frame. Missing/malformed IPC evidence is an error; never retry or skip a row.
#include <rclcpp/rclcpp.hpp>
#include <can_bus/msg/frame.hpp>
#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <fcntl.h>
#include <unistd.h>
#include <sys/prctl.h>
#include <signal.h>
namespace {
#ifdef BILATERAL_OBSERVE_TX
constexpr char topic[]="/can/main/tx_observed";
constexpr char node_prefix[]="contact_raw_tx_";
#else
constexpr char topic[]="/can/main/rx";
constexpr char node_prefix[]="contact_raw_rx_";
#endif
constexpr std::uint32_t magic=0x31585243u;
struct Packet {
  std::uint32_t magic_number, seq;
  std::uint64_t received, header;
  std::uint32_t can_id;
  std::uint8_t flags, length, size, reserved;
  std::array<std::uint8_t,64> data;
};
static_assert(sizeof(Packet)==96,"IPC wire layout");
}
int main(int argc,char **argv) {
  try {
    if(argc!=3 || std::string(argv[1])!="--parent")return 2;
    const auto parent=std::stol(argv[2]);
    if(prctl(PR_SET_PDEATHSIG,SIGTERM)!=0 || getppid()!=parent)return 3;
    const int flags=fcntl(STDOUT_FILENO,F_GETFL);
    if(flags<0 || fcntl(STDOUT_FILENO,F_SETFL,flags|O_NONBLOCK)<0)return 4;
    rclcpp::init(0,nullptr);
    auto options=rclcpp::NodeOptions().enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false);
    auto node=std::make_shared<rclcpp::Node>(std::string(node_prefix)+std::to_string(getpid()),options);
    std::uint32_t seq=0;
    using Frame=can_bus::msg::Frame;
    auto sub=node->create_subscription<Frame>(topic,rclcpp::QoS(4096).reliable().durability_volatile(),[&](const Frame &f){
      if(f.header.stamp.sec<0 || f.header.stamp.nanosec>=1000000000U || f.data.size()>64 || !f.received_steady || seq==UINT32_MAX)
        throw std::runtime_error("invalid raw frame clock/size/sequence");
      Packet p{};p.magic_number=magic;p.seq=++seq;p.received=f.received_steady;
      p.header=static_cast<std::uint64_t>(f.header.stamp.sec)*1000000000ULL+f.header.stamp.nanosec;
      p.can_id=f.can_id;p.flags=f.extended|(f.rtr<<1)|(f.error<<2)|(f.fd<<3)|(f.brs<<4);
      p.length=f.length;p.size=static_cast<std::uint8_t>(f.data.size());std::copy(f.data.begin(),f.data.end(),p.data.begin());
      if(write(STDOUT_FILENO,&p,sizeof(p))!=static_cast<ssize_t>(sizeof(p))) throw std::runtime_error("raw IPC unavailable/overflow");
    });
    rclcpp::spin(node);sub.reset();node.reset();if(rclcpp::ok())rclcpp::shutdown();return 0;
  }catch(const std::exception &e){fprintf(stderr,"raw RX observer: %s\n",e.what());return 1;}
}
