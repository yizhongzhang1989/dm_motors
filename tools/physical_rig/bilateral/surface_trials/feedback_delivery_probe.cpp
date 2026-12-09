// Read-only ROS delivery probe. No motor requests, services or publishers.
#include <rclcpp/rclcpp.hpp>
#include <dm_motor_interfaces/msg/motor_feedback.hpp>
#include <dm_motor_interfaces/msg/motor_state.hpp>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <string>
#include <vector>

using Feedback = dm_motor_interfaces::msg::MotorFeedback;
using State = dm_motor_interfaces::msg::MotorState;
using Steady = std::chrono::steady_clock;
struct Row {
  int axis, lane; // 0: feedback BE, 1: feedback reliable, 2: state BE
  double arrival, receive, position;
  int64_t wall, dds_source, dds_received, header;
  uint64_t count;
  int phase, status;
  bool active;
};

int main(int argc, char ** argv) {
  if (argc != 4) {return 64;}
  const std::filesystem::path output(argv[1]);
  const double duration = std::stod(argv[2]);
  const bool dual = std::string(argv[3]) == "dual";
  if (!output.is_absolute() || std::filesystem::exists(output) ||
      !(duration > 0 && duration <= 60) || (!dual && std::string(argv[3]) != "be")) {return 65;}
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("contact_delivery_probe",
    rclcpp::NodeOptions().enable_rosout(false).start_parameter_services(false)
      .start_parameter_event_publisher(false));
  std::vector<Row> rows;
  const size_t capacity = static_cast<size_t>(duration * 10000) + 10000;
  rows.reserve(capacity);
  bool overflow = false;
  auto save = [&](int axis, int lane, double receive, double position, uint64_t count,
      int phase, int status, bool active, int64_t header, const rclcpp::MessageInfo & info) {
    const auto arrival = Steady::now();
    const auto wall = std::chrono::system_clock::now();
    const auto & rmw = info.get_rmw_message_info();
    if (rows.size() == capacity) {overflow = true; return;}
    rows.push_back({axis, lane, std::chrono::duration<double>(arrival.time_since_epoch()).count(),
      receive, position, std::chrono::duration_cast<std::chrono::nanoseconds>(wall.time_since_epoch()).count(),
      rmw.source_timestamp, rmw.received_timestamp, header, count, phase, status, active});
  };
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
  for (int axis = 1; axis <= 3; ++axis) {
    for (int lane = 0; lane < (dual ? 2 : 1); ++lane) {
      auto qos = rclcpp::QoS(4096).durability_volatile();
      if (lane) {qos.reliable();} else {qos.best_effort();}
      subscriptions.push_back(node->create_subscription<Feedback>(
        "/motor_" + std::to_string(axis) + "/feedback", qos,
        [&, axis, lane](Feedback::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
          save(axis, lane, msg->receive_time, msg->position, msg->feedback_count,
            -1, -1, msg->target_active, 0, info);
        }));
    }
    subscriptions.push_back(node->create_subscription<State>(
      "/motor_" + std::to_string(axis) + "/state", rclcpp::QoS(4096).best_effort(),
      [&, axis](State::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        save(axis, 2, msg->feedback_receive_time, msg->position, msg->feedback_count,
          msg->phase, msg->status, msg->target_active,
          static_cast<int64_t>(msg->header.stamp.sec) * 1000000000 + msg->header.stamp.nanosec, info);
      }));
  }
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto start = Steady::now();
  while (rclcpp::ok() && Steady::now() - start < std::chrono::duration<double>(duration)) {
    executor.spin_once(std::chrono::milliseconds(1));
  }
  const auto finished = Steady::now();
  executor.remove_node(node);
  subscriptions.clear(); node.reset(); rclcpp::shutdown();
  std::ofstream file(output);
  file << "axis,lane,arrival,receive,position,wall_ns,dds_source_ns,dds_received_ns,header_ns,count,phase,status,active\n";
  file << std::setprecision(17);
  for (const auto & r : rows) {
    file << r.axis << ',' << r.lane << ',' << r.arrival << ',' << r.receive << ',' << r.position << ','
      << r.wall << ',' << r.dds_source << ',' << r.dds_received << ',' << r.header << ',' << r.count << ','
      << r.phase << ',' << r.status << ',' << r.active << '\n';
  }
  file << "# started=" << std::chrono::duration<double>(start.time_since_epoch()).count()
       << " finished=" << std::chrono::duration<double>(finished.time_since_epoch()).count()
       << " rows=" << rows.size() << " overflow=" << overflow << '\n';
  return file.good() && !overflow && !rows.empty() ? 0 : 1;
}
