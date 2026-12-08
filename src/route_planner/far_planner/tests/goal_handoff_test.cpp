#include "far_planner/far_planner.h"
#include <cassert>

struct FARGoalContractTest {
  static void Run(FARMaster& planner) {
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
