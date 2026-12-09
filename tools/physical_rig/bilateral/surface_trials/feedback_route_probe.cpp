// Subscriber-only route/feedback clock probe; no motor requests or publishers.
#include <rclcpp/rclcpp.hpp>
#include <can_bus/msg/frame.hpp>
#include <dm_motor_interfaces/msg/motor_feedback.hpp>
#include <dm_motor_interfaces/msg/motor_state.hpp>
#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

using Feedback = dm_motor_interfaces::msg::MotorFeedback;
using State = dm_motor_interfaces::msg::MotorState;
using Wire = can_bus::msg::Frame;
using Clock = std::chrono::steady_clock;
static int64_t steady_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}
struct Row {
  int axis, lane; // 0 feedback, 2 state, 3 exact client RX, 4 global RX observer
  int64_t before, wall, after, receive, source, delivered;
  uint64_t count, cycles, accepted;
  int phase, status;
  bool active;
};

int main(int argc, char ** argv) {
  // Exact three token strings are supplied by the already verified live manifest.
  if (argc != 7) {return 64;}
  const std::filesystem::path output(argv[1]);
  const double duration = std::stod(argv[2]);
  if (!output.is_absolute() || std::filesystem::exists(output) ||
    !(duration > 0 && duration <= 60)) {return 65;}
  const std::string bus(argv[3]);
  if (bus.empty() || bus.front() != '/' || bus.back() == '/' ||
      bus.find_first_not_of("/abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") != std::string::npos) {return 66;}
  std::array<std::string, 3> tokens{argv[4], argv[5], argv[6]};
  for (const auto & token : tokens) {
    if (token.empty() || token.find_first_not_of("c0123456789_") != std::string::npos) {return 66;}
  }
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("contact_route_probe",
    rclcpp::NodeOptions().enable_rosout(false).start_parameter_services(false)
      .start_parameter_event_publisher(false));
  const size_t capacity = static_cast<size_t>(duration * 16000) + 16000;
  std::vector<Row> rows; rows.reserve(capacity);
  bool overflow = false;
  auto save = [&](int axis, int lane, int64_t receive, uint64_t count, uint64_t cycles,
      uint64_t accepted, int phase, int status, bool active, const rclcpp::MessageInfo & info) {
    const auto before = steady_ns();
    const auto wall = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    const auto after = steady_ns();
    if (rows.size() == capacity) {overflow = true; return;}
    const auto & rmw = info.get_rmw_message_info();
    rows.push_back({axis, lane, before, wall, after, receive, rmw.source_timestamp,
      rmw.received_timestamp, count, cycles, accepted, phase, status, active});
  };
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
  auto raw = [&](int expected_axis, int lane, Wire::ConstSharedPtr msg,
      const rclcpp::MessageInfo & info) {
    if (msg->can_id != 0 || msg->length != 8 || msg->data.size() != 8 ||
        msg->fd || msg->extended || msg->rtr || msg->error) {return;}
    const int axis = msg->data[0] & 15;
    if (axis < 1 || axis > 3 || (expected_axis && axis != expected_axis)) {return;}
    if (msg->data[1] == 0 && (msg->data[2] == 0x33 || msg->data[2] == 0x55 ||
        msg->data[2] == 0xaa)) {return;}
    save(axis, lane, static_cast<int64_t>(msg->received_steady), 0, 0, 0,
      -1, msg->data[0] >> 4, false, info);
  };
  for (int axis = 1; axis <= 3; ++axis) {
    subscriptions.push_back(node->create_subscription<Feedback>(
      "/motor_" + std::to_string(axis) + "/feedback", rclcpp::QoS(4096).best_effort(),
      [&, axis](Feedback::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        save(axis, 0, static_cast<int64_t>(msg->receive_time * 1e9), msg->feedback_count,
          0, msg->applied_target_sequence, -1, -1, msg->target_active, info);
      }));
    subscriptions.push_back(node->create_subscription<State>(
      "/motor_" + std::to_string(axis) + "/state", rclcpp::QoS(4096).best_effort(),
      [&, axis](State::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        save(axis, 2, static_cast<int64_t>(msg->feedback_receive_time * 1e9),
          msg->feedback_count, msg->control_cycle_count, msg->accepted_target_sequence,
          msg->phase, msg->status, msg->target_active, info);
      }));
    subscriptions.push_back(node->create_subscription<Wire>(
      bus + "/clients/" + tokens[axis-1] + "/rx", rclcpp::QoS(4096).best_effort(),
      [&, axis](Wire::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {raw(axis, 3, msg, info);}));
  }
  subscriptions.push_back(node->create_subscription<Wire>(bus + "/rx", rclcpp::QoS(4096).best_effort(),
    [&](Wire::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {raw(0, 4, msg, info);}));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto start = Clock::now();
  while (rclcpp::ok() && Clock::now()-start < std::chrono::duration<double>(duration)) {
    executor.spin_once(std::chrono::milliseconds(1));
  }
  const auto finished = steady_ns();
  executor.remove_node(node); subscriptions.clear(); node.reset(); rclcpp::shutdown();
  std::ofstream file(output);
  file << "axis,lane,before_ns,wall_ns,after_ns,receive_ns,source_ns,delivered_ns,count,cycles,accepted,phase,status,active\n";
  for (const auto & r : rows) {
    file << r.axis << ',' << r.lane << ',' << r.before << ',' << r.wall << ',' << r.after << ','
      << r.receive << ',' << r.source << ',' << r.delivered << ',' << r.count << ',' << r.cycles << ','
      << r.accepted << ',' << r.phase << ',' << r.status << ',' << r.active << '\n';
  }
  file << "# finished_ns=" << finished << " rows=" << rows.size() << " overflow=" << overflow << '\n';
  return file.good() && !overflow && !rows.empty() ? 0 : 1;
}
