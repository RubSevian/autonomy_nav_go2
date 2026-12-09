/**
 * @file far_planner_node.cpp
 * @brief Far planner node component implementation and executable support.
 */
#include "far_planner/far_planner.h"

/**
 * @brief Initialize this executable and run the FARMaster component with its configured interfaces.
 * @param[in] argc Number of command-line arguments, including the executable name.
 * @param argv Command-line argument vector; mode and configuration choices are parsed by this
 *   executable.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(int argc, char** argv){
  rclcpp::init(argc, argv);

  try {
    auto far_planner_node = std::make_shared<FARMaster>();
    far_planner_node->Init();
    if (rclcpp::ok()) rclcpp::spin(far_planner_node->GetNodeHandle());
  } catch (const rclcpp::exceptions::RCLError&) {
    // SIGINT may arrive while Init allocates the graph/map and ROS publishers.
    // Suppress only shutdown-context errors; real initialization errors propagate.
    if (rclcpp::ok()) throw;
  }
  if (rclcpp::ok()) rclcpp::shutdown();

  return 0;
}
