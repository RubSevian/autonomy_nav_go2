/**
 * @file start_before_traversability_test.cpp
 * @brief Start before traversability test assertion fixtures and regression contracts.
 */
// Reproduce early-goal correction before any traversability callback. This
// exercises the actual GraphPlanner/ContourGraph code, not a copied algorithm.
#include "far_planner/graph_planner.h"
#include <cassert>
#include <limits>

/**
 * @brief Run the assertions and fixtures for start before traversability contracts.
 * @param[in] argc Number of command-line arguments, including the executable name.
 * @param argv Command-line argument vector; mode and configuration choices are parsed by this
 *   executable.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  {
    auto node = std::make_shared<rclcpp::Node>("far_start_dependency_test");
    FARUtil::kLeafSize = .1f;
    FARUtil::kSensorRange = 10.f;
    FARUtil::kTolerZ = 1.f;
    FARUtil::odom_pos = Point3D(0,0,0);
    GraphPlanner planner;
    GraphPlannerParams parameters{};
    parameters.adjust_radius = .8f;
    planner.Init(node, parameters);
    auto goal = std::make_shared<NavNode>();
    auto start = std::make_shared<NavNode>();
    goal->position = Point3D(1,0,.34f);
    start->position = Point3D(0,0,.34f);
    assert(!planner.GetOdomNodePtr());
    assert(!planner.ReEvaluateGoalPosition(goal, nullptr, false));
    assert(!planner.ReEvaluateGoalPosition(nullptr, start, false));
    assert(planner.ReEvaluateGoalPosition(goal, start, false));
    assert(!planner.GetOdomNodePtr());  // No implicit traversability prerequisite.
    assert(std::isfinite(goal->position.x));
    // The test planner's original goal is (0,0). Occupy it even though the
    // contour graph has no segments, then swap two equidistant free regions.
    FARUtil::kObsInflate = 1;
    PointCloudPtr obs(new pcl::PointCloud<PCLPoint>());
    PointCloudPtr free(new pcl::PointCloud<PCLPoint>());
    auto sample = [](float x, float y) {
      PCLPoint p{};
      p.x = x; p.y = y; p.z = 0.f;
      return p;
    };
    const Point3D origin(0,0,0);
    obs->push_back(sample(0,0));
    for (float sign : {-1.f, 1.f}) {
      free->clear();
      free->push_back(sample(.4f * sign, 0));
      planner.UpdateFreeTerrainGrid(origin, obs, free);
      assert(planner.ReEvaluateGoalPosition(goal, start, false));
      assert(planner.GoalCorrectionReason() == "GRID_ORIGIN_OCCUPIED");
      assert(std::abs(goal->position.x - sign * .3f) < 1.e-5f);
      assert(std::abs(goal->position.y) < 1.e-5f);
    }
    // A diagonal can be closer in XY even if it is farther in grid steps.
    free->clear();
    free->push_back(sample(.6f,0));
    free->push_back(sample(.4f,.4f));
    planner.UpdateFreeTerrainGrid(origin, obs, free);
    assert(planner.ReEvaluateGoalPosition(goal, start, false));
    assert(std::abs(goal->position.x - .3f) < 1.e-5f);
    assert(std::abs(goal->position.y - .3f) < 1.e-5f);
    // Mixed cells and square corners outside the disk cannot authorize motion.
    free->clear();
    free->push_back(sample(0,0));
    free->push_back(sample(.8f,.8f));
    free->push_back(sample(-5.f,0));  // not a neighbour of the leftmost cell
    free->push_back(sample(0,-5.f));
    planner.UpdateFreeTerrainGrid(origin, obs, free);
    assert(!planner.ReEvaluateGoalPosition(goal, start, false));
    assert(planner.GoalCorrectionReason() == "NO_FREE_CELL");
    obs->clear();
    planner.UpdateFreeTerrainGrid(origin, obs, free);
    assert(planner.ReEvaluateGoalPosition(goal, start, false));
    assert(goal->position.x == 0.f && goal->position.y == 0.f);
    start->position.x = std::numeric_limits<float>::quiet_NaN();
    const auto previous = goal->position;
    assert(!planner.ReEvaluateGoalPosition(goal, start, false));
    assert(goal->position.x == previous.x && goal->position.z == previous.z);
  }
  rclcpp::shutdown();
}
