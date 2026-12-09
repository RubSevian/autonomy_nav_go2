/**
 * @file teleop_panel.h
 * @brief Teleop panel interfaces, state and value helpers.
 */
#ifndef TELEOP_PANEL_H
#define TELEOP_PANEL_H

#ifndef Q_MOC_RUN
# include <rclcpp/rclcpp.hpp>
# include <rviz_common/panel.hpp>
#endif

#include <stdio.h>

#include <QPainter>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QTimer>
#include <QPushButton>
#include <QCheckBox>
#include <QFileDialog>

#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/joy.hpp>

/**
 * @brief Q line edit state and value representation used by this component.
 */
class QLineEdit;

namespace teleop_rviz_plugin
{

/**
 * @brief RViz pointer-control widget emitting held linear/angular velocity requests.
 */
class DriveWidget;

/**
 * @brief RViz operator panel forwarding explicit user controls and retained panel settings.
 */
class TeleopPanel: public rviz_common::Panel
{
Q_OBJECT
public:
  /**
   * @brief Construct TeleopPanel from the supplied dependencies and initial configuration.
   * @param parent Parent widget forwarded to the RViz panel base constructor. Initializes
   *   `rviz_common::Panel` base.
   */
  TeleopPanel( QWidget* parent = 0 );

public Q_SLOTS:
  /**
   * @brief Replace the configured vel.
   * @param[in] linear_velocity_ Linear velocity value in the representation given by `float
   *   linear_velocity_`.
   * @param[in] angular_velocity_ Angular velocity value in the representation given by `float
   *   angular_velocity_`.
   * @param[in] mouse_pressed_ Whether mouse pressed is selected for this operation.
   */
  void setVel( float linear_velocity_, float angular_velocity_, bool mouse_pressed_ );

protected Q_SLOTS:
  /**
   * @brief Handle the first operator-panel button action.
   */
  void pressButton1();
  /**
   * @brief Publish the current operator velocity request.
   */
  void sendVel();

protected:
  DriveWidget* drive_widget_;

  // ROS2 uses smart pointers for publishers and subscribers
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr velocity_publisher_;

  // Use shared pointer for the node
  rclcpp::Node::SharedPtr node_;

  QPushButton *push_button_1_;

  float linear_velocity_;
  float angular_velocity_;
  bool mouse_pressed_;
  bool mouse_pressed_sent_;
};

}

#endif // TELEOP_PANEL_H
