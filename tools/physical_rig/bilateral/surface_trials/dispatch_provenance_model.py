"""Install broker dispatch provenance in an independent frozen-source copy."""
from pathlib import Path
from inactive_spring_memory_model import replace_once


def install(source):
    root=Path(source)
    (root/'include/can_bus/send_completion.hpp').write_bytes(Path(__file__).with_name('send_completion.hpp').read_bytes())
    (root/'msg/TxCompletion.msg').write_bytes(Path(__file__).with_name('TxCompletion.msg').read_bytes())
    path=root/'include/can_bus/router.hpp';text=path.read_text()
    text=replace_once(text,'class Router\n{','''enum class DispatchOrigin : uint8_t {Submitted=0, Withdrawal=1, Shutdown=2};
// Selection is not transmission. This record survives coalescing/priority
// selection and preserves the exact request identity until host send returns.
struct Dispatch
{
  Frame frame;
  std::string token, client_name;
  uint64_t epoch{0}, sequence{0}, sent_steady{0};
  uint8_t priority{0};
  bool active{false};
  DispatchOrigin origin{DispatchOrigin::Submitted};
  uint64_t dispatch_id{0}, selected_steady{0}, expires_steady{0};
};
class Router
{''')
    text=replace_once(text,'  std::vector<Frame> drain(double now, bool transmit_ready = true);','''  std::vector<Frame> drain(double now, bool transmit_ready = true);
  std::vector<Dispatch> drain_dispatch(double now, bool transmit_ready = true);''')
    text=replace_once(text,'  std::deque<Frame> emergency_;','''  std::deque<Dispatch> emergency_;
  uint64_t next_dispatch_{0};
  Dispatch submitted(const Client &, const Client::Pending &) const;
  Dispatch generated(const Client &, const Frame &, DispatchOrigin) const;''')
    path.chmod(0o644);path.write_text(text)
    path=root/'src/router.cpp';text=path.read_text()
    text=replace_once(text,'void Router::revoke(Client & c, bool explicit_stop)','''Dispatch Router::submitted(const Client & c, const Client::Pending & p) const
{
  Dispatch d;d.frame=p.frame;d.token=c.token;d.client_name=c.name;d.epoch=epoch;
  d.sequence=p.sequence;d.sent_steady=p.sent_steady;d.priority=p.priority;d.active=p.active;
  d.expires_steady=static_cast<uint64_t>(p.expires*1e9);return d;
}
Dispatch Router::generated(const Client & c, const Frame & f, DispatchOrigin origin) const
{
  Dispatch d;d.frame=f;d.token=c.token;d.client_name=c.name;d.epoch=epoch;
  d.origin=origin;d.priority=dm_disable(f) ? 1 : 0;return d;
}
void Router::revoke(Client & c, bool explicit_stop)''')
    assert text.count('emergency_.push_back(f);')==2
    text=text.replace('emergency_.push_back(f);','emergency_.push_back(generated(c,f,DispatchOrigin::Shutdown));')
    assert text.count('emergency_.push_back(pending.frame);')==2
    text=text.replace('emergency_.push_back(pending.frame);','emergency_.push_back(submitted(c,pending));')
    assert text.count('emergency_.push_back(*c.neutral);')==4
    text=text.replace('emergency_.push_back(*c.neutral);','emergency_.push_back(generated(c,*c.neutral,DispatchOrigin::Withdrawal));')
    assert text.count('return same(f, *c.neutral);')==2 and text.count('return same(f, pending.frame);')==1
    text=text.replace('return same(f, *c.neutral);','return same(f.frame, *c.neutral);').replace('return same(f, pending.frame);','return same(f.frame, pending.frame);')
    text=replace_once(text,'std::vector<Frame> Router::drain(double now, bool transmit_ready)','''std::vector<Frame> Router::drain(double now, bool transmit_ready)
{
  const auto selected=drain_dispatch(now,transmit_ready);
  std::vector<Frame> result;result.reserve(selected.size());
  for(const auto& item:selected)result.push_back(item.frame);
  return result;
}
std::vector<Dispatch> Router::drain_dispatch(double now, bool transmit_ready)''')
    text=replace_once(text,'  std::vector<Frame> result;\n  if (transmit_ready)', '  std::vector<Dispatch> result;\n  if (transmit_ready)')
    text=replace_once(text,'if (c.activity_requires_stop && confirms_stop(c, frame))\n        {c.stop_dispatched_steady', 'if (c.activity_requires_stop && confirms_stop(c, frame.frame))\n        {c.stop_dispatched_steady')
    text=replace_once(text,'result.insert(result.begin() + priority_end, stop->frame);','result.insert(result.begin() + priority_end, submitted(c,*stop));')
    text=replace_once(text,'    if (optional) {result.push_back(frame);}\n    else {result.insert(result.begin() + ordinary_end, frame); ++ordinary_end;}', '''    if (optional) {result.push_back(submitted(c,pending));}
    else {result.insert(result.begin() + ordinary_end, submitted(c,pending)); ++ordinary_end;}''')
    text=replace_once(text,'  return result;\n}\nvoid Router::withdraw()', '''  // IDs follow the final wire order, including STOP priority insertions.
  // Queued, expired or coalesced requests never acquire a dispatch ID.
  for(auto& d:result) {
    d.dispatch_id=++next_dispatch_;d.selected_steady=static_cast<uint64_t>(now*1e9);
  }
  return result;
}
void Router::withdraw()''')
    path.chmod(0o644);path.write_text(text)
    path=root/'src/bus_node.cpp';text=path.read_text()
    text='#include "can_bus/send_completion.hpp"\n#include "can_bus/msg/tx_completion.hpp"\n'+text
    text=replace_once(text,'using Removed = can_bus::msg::OptionalReadRemoved;','using Removed = can_bus::msg::OptionalReadRemoved;\nusing Completed = can_bus::msg::TxCompletion;')
    text=replace_once(text,'  can_bus::Router router_;','  can_bus::Router router_;\n  can_bus::SendCompletionBoundary completion_boundary_;')
    text=replace_once(text,'  rclcpp::Publisher<Removed>::SharedPtr optional_removed_;','  rclcpp::Publisher<Removed>::SharedPtr optional_removed_;\n  rclcpp::Publisher<Completed>::SharedPtr completed_tx_;')
    text=replace_once(text,'    std::pair<rclcpp::Publisher<Removed>::SharedPtr, Removed>>;','    std::pair<rclcpp::Publisher<Removed>::SharedPtr, Removed>,\n    std::pair<rclcpp::Publisher<Completed>::SharedPtr, Completed>>;')
    begin=text.index('  void transmit(const can_bus::Frame & f)')
    end=text.index('  void drain_transmit()',begin)
    text=text[:begin]+'''  void transmit(const can_bus::Dispatch & selected)
  {
    Wire observed;
    const auto completion=completion_boundary_.transmit(selected,[&](const can_bus::Frame& f) {
      observed=encode(f);
      if (backend_ == "virtual") {
        observed.header.stamp=now();
        observed.received_steady=static_cast<uint64_t>(can_bus::steady_seconds()*1e9);
        wire_tx_->publish(observed);
      } else {
        if(transport_)transport_->send(f);
        else {auto m=encode(f);m.header.stamp=now();wire_tx_->publish(m);}
        observed.header.stamp=now();
        observed.received_steady=static_cast<uint64_t>(can_bus::steady_seconds()*1e9);
      }
    },[]{return static_cast<uint64_t>(can_bus::steady_seconds()*1e9);});
    ++tx_;
    observe(tx_observed_,observed);
    // This witness is asynchronous and may drop. The local completion above is
    // established before observers; future ledgers must commit locally there.
    Completed message;message.header=observed.header;
    message.token=selected.token;message.client_name=selected.client_name;
    message.epoch=selected.epoch;message.request_sequence=selected.sequence;
    message.origin=static_cast<uint8_t>(selected.origin);message.priority=selected.priority;
    message.active=selected.active;message.dispatch_id=selected.dispatch_id;
    message.submitted_steady=selected.sent_steady;message.selected_steady=selected.selected_steady;
    message.expires_steady=selected.expires_steady;
    message.send_started_steady=completion.started_steady;
    message.send_completed_steady=completion.completed_steady;message.frame=observed;
    observe(completed_tx_,message);
  }
''' +text[end:]
    assert text.count('router_.drain(')==3;text=text.replace('router_.drain(','router_.drain_dispatch(')
    text=replace_once(text,'BusNode() : Node("can_bus"), router_(epoch())','BusNode() : Node("can_bus"), router_(epoch()), completion_boundary_(router_.epoch)')
    text=replace_once(text,'    optional_removed_ = create_publisher<Removed>("optional_read_removed", qos);','    optional_removed_ = create_publisher<Removed>("optional_read_removed", qos);\n    completed_tx_ = create_publisher<Completed>("tx_completed", qos);')
    path.chmod(0o644);path.write_text(text)
    path=root/'CMakeLists.txt';text=path.read_text()
    text=replace_once(text,'  "msg/OptionalReadRemoved.msg"','  "msg/OptionalReadRemoved.msg" "msg/TxCompletion.msg"')
    text=replace_once(text,'  ament_add_gtest(test_router test/test_router.cpp)','  ament_add_gtest(test_dispatch test/test_dispatch.cpp)\n  target_link_libraries(test_dispatch can_bus_transport)\n  ament_add_gtest(test_router test/test_router.cpp)')
    path.chmod(0o644);path.write_text(text)
