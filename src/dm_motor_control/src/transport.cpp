#include "dm_motor_control/core.hpp"
#include "dm_motor_control/runtime.hpp"
#include <algorithm>
#include <stdexcept>
namespace dm_motor
{
double steady_seconds() {return can_bus::steady_seconds();}
namespace
{
can_bus::Frame generic(const Frame & f)
{
  can_bus::Frame result;
  result.id = f.id; result.length = f.length; result.channel = f.channel;
  result.fd = f.fd; result.brs = f.brs;
  std::copy(f.data.begin(), f.data.end(), result.data.begin());
  return result;
}
std::vector<Frame> motor_frames(const std::vector<can_bus::Frame> & frames)
{
  std::vector<Frame> result;
  for (const auto & f : frames) {
    if (f.length > 8 || f.extended || f.rtr || f.error || f.id > 0x7ff) {continue;}
    Frame out;
    out.id = f.id; out.length = f.length; out.channel = f.channel; out.fd = f.fd; out.brs = f.brs;
    out.received_steady = f.received_steady;
    std::copy_n(f.data.begin(), f.length, out.data.begin()); result.push_back(out);
  }
  return result;
}
class SocketCanWrapper final : public Transport
{
  std::unique_ptr<can_bus::Transport> transport_;
public:
  SocketCanWrapper(const std::string & interface, bool fd)
  : transport_(can_bus::make_socketcan_transport(interface, fd)) {}
  void send(const Frame & f) override {transport_->send(generic(f));}
  std::vector<Frame> receive() override {return motor_frames(transport_->receive());}
};
}
std::unique_ptr<Transport> make_socketcan_transport(const std::string & interface, bool fd)
{return std::make_unique<SocketCanWrapper>(interface, fd);}
}
