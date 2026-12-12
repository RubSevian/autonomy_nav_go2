#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>

#include "local_planner/path_reference.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "visibility_graph_msg/msg/route_waypoint.hpp"

namespace local_planner {
using Route = visibility_graph_msg::msg::RouteWaypoint;

inline int64_t stampNs(const builtin_interfaces::msg::Time &stamp) {
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) return 0;
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

inline uint64_t steadyNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Both consumers are on the Jetson. Order revocations and waypoints using the
// same monotonic clock as FAR's planner heartbeat, even across a FAR restart.
class RouteInput {
 public:
  bool update(const Route &next, uint64_t now) {
    if (next.observed_ns <= current_.observed_ns || next.observed_ns > now) return false;
    current_ = next;
    const auto &p = next.waypoint.point;
    current_.active = next.active && !next.session_id.empty() &&
        next.goal_revision && next.waypoint_revision && stampNs(next.goal_stamp) > 0 &&
        stampNs(next.waypoint.header.stamp) >= stampNs(next.goal_stamp) &&
        next.waypoint.header.frame_id == "map" &&
        std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
    return true;
  }

  bool valid(uint64_t now, double timeout) const {
    return current_.active && now >= current_.observed_ns &&
        (now - current_.observed_ns) * 1.e-9 <= timeout;
  }

  bool matches(const Route &other) const {
    return current_.active && other.active && other.session_id == current_.session_id &&
        other.goal_stamp == current_.goal_stamp &&
        other.goal_revision == current_.goal_revision &&
        other.waypoint_revision == current_.waypoint_revision &&
        other.waypoint.point.x == current_.waypoint.point.x &&
        other.waypoint.point.y == current_.waypoint.point.y;
  }

  const Route &current() const { return current_; }

 private:
  Route current_;
};

inline bool acceptTerrain(const sensor_msgs::msg::PointCloud2 &cloud, int64_t last,
                          int64_t now, double timeout) {
  const auto stamp = stampNs(cloud.header.stamp);
  if (cloud.header.frame_id != "map" || !measurementFresh(stamp, now, timeout) ||
      (stamp <= last && last <= now) || !cloud.width || !cloud.height ||
      cloud.is_bigendian || cloud.point_step < 4 * sizeof(float) ||
      uint64_t(cloud.width) * cloud.point_step > cloud.row_step ||
      uint64_t(cloud.height) * cloud.row_step != cloud.data.size()) return false;
  for (const char *name : {"x", "y", "z", "intensity"}) {
    const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(),
        [name](const auto &f) { return f.name == name; });
    if (field == cloud.fields.end() || field->count != 1 ||
        field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        field->offset > cloud.point_step - sizeof(float)) return false;
  }
  return true;
}
}  // namespace local_planner
