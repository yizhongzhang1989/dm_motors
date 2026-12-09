#pragma once
#include <cstddef>
#include <set>
#include <string>
#include <vector>
namespace spatial_ripple {
struct TargetEndpoint {
  std::string node_name, node_namespace, type, gid;
  bool compatible{};
  int reliability{}, durability{};
  std::size_t depth{}; // FastDDS graph depth0 means unreported; not a match policy.
};
struct DiscoveryCheck {
  bool ready{};
  std::size_t compatible_count{}, recorder_count{};
  std::string recorder_gid, reason;
};
inline DiscoveryCheck recorder_discovery(const std::vector<TargetEndpoint> &endpoints,
    std::size_t matched_count, const std::string &recorder_node) {
  DiscoveryCheck out;
  std::set<std::string> gids;
  for (const auto &e : endpoints) {
    if (e.gid.empty() || e.gid.find_first_not_of('0') == std::string::npos || !gids.insert(e.gid).second) {
      out.reason = "invalid_or_duplicate_endpoint_gid"; return out;
    }
    const bool type_matches = e.type == "dm_motor_interfaces/msg/MotorSetpoint";
    if (type_matches && e.compatible) ++out.compatible_count;
    if (e.node_name == recorder_node) {
      ++out.recorder_count;
      if (e.node_namespace != "/" || !type_matches || !e.compatible ||
          e.reliability != 1 || e.durability != 2) {
        out.reason = "recorder_endpoint_type_namespace_or_qos"; return out;
      }
      out.recorder_gid = e.gid;
    }
  }
  if (out.recorder_count != 1) out.reason = "recorder_endpoint_missing_or_ambiguous";
  else if (matched_count < 2 || matched_count != out.compatible_count)
    out.reason = "matched_count_does_not_cover_compatible_graph";
  else out.ready = true;
  return out;
}
} // namespace spatial_ripple
