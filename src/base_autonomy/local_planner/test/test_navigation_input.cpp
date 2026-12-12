#include "gtest/gtest.h"
#include "local_planner/navigation_input.hpp"
#include <limits>

namespace {
local_planner::Route example() {
  local_planner::Route r;
  r.active = true;
  r.session_id = "session";
  r.goal_revision = r.waypoint_revision = 1;
  r.goal_stamp.sec = r.waypoint.header.stamp.sec = 1;
  r.waypoint.header.frame_id = "map";
  r.observed_ns = 100;
  return r;
}

TEST(Route, CancelAndRestart) {
  local_planner::RouteInput in;
  auto a = example();
  EXPECT_FALSE(in.valid(100, 1));
  ASSERT_TRUE(in.update(a, 100));
  EXPECT_TRUE(in.valid(101, 1));
  EXPECT_FALSE(in.valid(1000000101, 1));
  auto stop = a;
  stop.active = false;
  stop.observed_ns = 110;
  ASSERT_TRUE(in.update(stop, 110));
  EXPECT_FALSE(in.update(a, 120));
  EXPECT_FALSE(in.matches(a));
  EXPECT_FALSE(in.valid(120, 1));
  auto next = a;
  next.session_id = "restarted";
  next.observed_ns = 130;
  EXPECT_FALSE(in.update(next, 120));
  ASSERT_TRUE(in.update(next, 130));
  EXPECT_FALSE(in.matches(a));
  EXPECT_TRUE(in.matches(next));
  next.waypoint.point.z += .01;
  EXPECT_TRUE(in.matches(next));
  next.waypoint.point.x += .01;
  EXPECT_FALSE(in.matches(next));
  next.waypoint.point.x = 0;
  ++next.waypoint_revision;
  EXPECT_FALSE(in.matches(next));
  --next.waypoint_revision;
  ++next.goal_stamp.nanosec;
  EXPECT_FALSE(in.matches(next));
}

TEST(Route, InvalidWaypointRevokesMotion) {
  for (int i = 0; i < 4; ++i) {
    auto a = example();
    local_planner::RouteInput in;
    ASSERT_TRUE(in.update(a, 100));
    a.observed_ns++;
    if (i == 0) a.waypoint.header.frame_id = "body";
    if (i == 1) a.waypoint.point.x = std::numeric_limits<double>::quiet_NaN();
    if (i == 2) a.goal_stamp.sec++;
    if (i == 3) a.goal_revision = 0;
    ASSERT_TRUE(in.update(a, 101));
    EXPECT_FALSE(in.valid(101, 1));
  }
}

TEST(Terrain, FreshMeasurementAndPointLayoutRequired) {
  sensor_msgs::msg::PointCloud2 c;
  c.header.frame_id = "map";
  c.header.stamp.sec = 1;
  c.width = c.height = 1;
  c.point_step = c.row_step = 16;
  for (const char *name : {"x","y","z","intensity"}) {
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = 4 * c.fields.size();
    f.datatype = f.FLOAT32;
    f.count = 1;
    c.fields.push_back(f);
  }
  constexpr int64_t t = 1000000000;
  const auto accept = [&](int64_t last, int64_t now) {
    return local_planner::acceptTerrain(c, last, now, .5);
  };
  EXPECT_FALSE(accept(0, t));
  c.data.resize(16);
  EXPECT_TRUE(accept(0, t));
  EXPECT_TRUE(accept(t-1, t + t/2));
  EXPECT_FALSE(accept(0, t + t/2 + 1));
  EXPECT_FALSE(accept(0, t-1));
  EXPECT_FALSE(accept(t, t+1));
  EXPECT_FALSE(accept(t+1, t+2));
  EXPECT_TRUE(accept(2*t, t));
  c.header.frame_id = "body";
  EXPECT_FALSE(accept(0, t));
  c.header.frame_id = "map";
  c.fields.pop_back();
  EXPECT_FALSE(accept(0, t));
}
}  // namespace
