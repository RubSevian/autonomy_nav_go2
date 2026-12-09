/**
 * @file goalpoint_tool.hpp
 * @brief Goalpoint tool interfaces, state and value helpers.
 */
#ifndef GoalPOINT_TOOL_H
#define GoalPOINT_TOOL_H


#include <QObject>

#include <sstream>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>

#include <sensor_msgs/msg/joy.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rviz_default_plugins/tools/pose/pose_tool.hpp>

#include <rviz_common/display_context.hpp>
#include <rviz_common/properties/string_property.hpp>
#include <rviz_common/tool.hpp>

namespace rviz_common
{
/**
 * @brief Display context state and value representation used by this component.
 */
class DisplayContext;
namespace properties
{
/**
 * @brief String property state and value representation used by this component.
 */
class StringProperty;
/**
 * @brief Qos profile property state and value representation used by this component.
 */
class QosProfileProperty;
}  // namespace properties
}  // namespace rviz_common

namespace goalpoint_rviz_plugin
{
/**
 * @brief Goalpoint tool state and value representation used by this component.
 */
class GoalpointTool : public rviz_default_plugins::tools::PoseTool
{
  Q_OBJECT
public:
  /**
   * @brief Construct GoalpointTool from the supplied dependencies and initial configuration.
   */
  GoalpointTool();

  /**
   * @brief Release the resources owned by this GoalpointTool instance.
   */
  ~GoalpointTool() override;

  /**
   * @brief Initialize the RViz tool and its configured middleware interfaces.
   */
  virtual void onInitialize() override;

protected:
  /**
   * @brief Handle incoming odom data and update the component state used by its processing loop.
   * @param[in] odom Odometry evidence used for the current pose or geometry update.
   */
  void odomHandler(const nav_msgs::msg::Odometry::ConstSharedPtr odom);
  /**
   * @brief Publish the operator-selected map pose through this RViz tool.
   * @param[in] x X value in the representation given by `double x`.
   * @param[in] y Y value in the representation given by `double y`.
   * @param[in] theta Unused by this implementation; retained by the declared interface.
   */
  void onPoseSet(double x, double y, double theta) override;

private Q_SLOTS:
  /**
   * @brief Update topic.
   */
  void updateTopic();

private:
  float vehicle_z;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr pub_joy_;
  
  rclcpp::Clock::SharedPtr clock_;
  
  rviz_common::properties::StringProperty * topic_property_;
  rviz_common::properties::QosProfileProperty * qos_profile_property_;

  rclcpp::QoS qos_profile_;
};
}


#endif  // GoalPOINT_RVIZ_PLUGIN_WAYPOINT_TOOL_H
