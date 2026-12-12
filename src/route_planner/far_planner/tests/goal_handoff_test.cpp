/**
 * @file goal_handoff_test.cpp
 * @brief Goal handoff test assertion fixtures and regression contracts.
 */
#include "far_planner/far_planner.h"
#include <cassert>

/**
 * @brief Far goal contract test state and value representation used by this component.
 */
struct FARGoalContractTest {
  /**
   * @brief Run the owned processing loop until its configured completion or stop condition.
   * @param[in,out] planner Planner exposing `goal_received_`, `has_goal_original_`,
   *   `has_committed_route_`, `navigation_active_`, `PublishNavigationActive`.
   */
  static void Run(FARMaster& planner) {
    planner.master_params_.world_frame = "map";
    planner.master_params_.voxel_dim = .01f;
    FARUtil::kFreeZ = .1f;
    PointCloud source;
    PCLPoint p{};
    p.x = 1.f;
    p.intensity = .01f;
    source.push_back(p);
    p.x = 2.f;
    p.intensity = .25f;
    source.push_back(p);
    auto cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
    pcl::toROSMsg(source, *cloud);
    cloud->header.frame_id = "map";
    PointCloudPtr out(new PointCloud), free(new PointCloud), obs(new PointCloud);
    assert(planner.ProcessCloud(cloud, out));
    FARUtil::ExtractFreeAndObsCloud(out, free, obs);
    assert(free->size() == 1 && free->front().x == 1.f);
    assert(obs->size() == 1 && obs->front().x == 2.f);
    out->clear();
    p.x = 42.f;
    out->push_back(p);
    cloud->header.frame_id = "unknown_lidar_frame";
    assert(!planner.ProcessCloud(cloud, out));
    assert(out->size() == 1 && out->front().x == 42.f);
    cloud->header.frame_id.clear();
    assert(!planner.ProcessCloud(cloud, out));
    assert(out->size() == 1 && out->front().x == 42.f);

    auto a=std::make_shared<NavNode>(); auto b=std::make_shared<NavNode>();
    a->position=Point3D(0,0,0); b->position=Point3D(1,2,0);
    const auto snapshot=FARMaster::RouteGeometry({a,b});
    assert(snapshot=="[[0,0],[1,2]]");
    b->position.x=7;
    assert(snapshot=="[[0,0],[1,2]]"); // immutable even if graph node moves
    assert(FARMaster::RouteGeometry({a})=="[]");
    assert(FARMaster::RouteGeometry({a,nullptr})=="[]");
    planner.goal_received_=true;
    planner.has_goal_original_=true;
    planner.has_committed_route_=true;
    planner.navigation_active_=true;
    planner.PublishNavigationActive(false);
    assert(!planner.navigation_active_);
    assert(!planner.has_committed_route_);
    assert(planner.goal_received_ && planner.has_goal_original_);
    // Heartbeats must not accidentally restore authorization or discard A.
    planner.PublishNavigationActive(false);
    assert(!planner.has_committed_route_ && planner.goal_received_);
    planner.PublishNavigationActive(true);
    assert(planner.navigation_active_ && !planner.has_committed_route_);
  }
};
/**
 * @brief Run the assertions and fixtures for goal handoff contracts.
 * @param[in] argc Number of command-line arguments, including the executable name.
 * @param argv Command-line argument vector; mode and configuration choices are parsed by this
 *   executable.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  {
    FARMaster planner;
    FARGoalContractTest::Run(planner);
    // The test can destroy the listener immediately after its spin thread is
    // created. Shut down the context first so an early cancel cannot race a
    // thread which has not entered spin yet and leave its destructor joining.
    rclcpp::shutdown();
  }
}
