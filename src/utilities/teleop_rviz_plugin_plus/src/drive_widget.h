/**
 * @file drive_widget.h
 * @brief Drive widget interfaces, state and value helpers.
 */
#ifndef DRIVE_WIDGET_H
#define DRIVE_WIDGET_H

#include <stdio.h>
#include <math.h>

#include <QPainter>
#include <QMouseEvent>

#include <QWidget>

namespace teleop_rviz_plugin_plus
{

/**
 * @brief RViz pointer-control widget emitting held linear/angular velocity requests.
 */
class DriveWidget: public QWidget
{
Q_OBJECT
public:
  /**
   * @brief Construct DriveWidget from the supplied dependencies and initial configuration.
   * @param parent Parent widget forwarded to the Qt base constructor. Initializes `QWidget`.
   */
  DriveWidget( QWidget* parent = 0 );
  /**
   * @brief Paint the control pad and the current requested-velocity indicator.
   * @param event Unused by this implementation; retained by the declared interface.
   */
  virtual void paintEvent( QPaintEvent* event );
  /**
   * @brief Translate the current pointer position into held linear and angular velocity requests.
   * @param event Incoming Qt paint or pointer event; the declared event type selects the available
   *   fields.
   */
  virtual void mouseMoveEvent( QMouseEvent* event );
  /**
   * @brief Begin held-pointer control and update its requested velocity.
   * @param event Incoming Qt paint or pointer event; the declared event type selects the available
   *   fields.
   */
  virtual void mousePressEvent( QMouseEvent* event );
  /**
   * @brief Release held-pointer control and emit a zero velocity request.
   * @param event Unused by this implementation; retained by the declared interface.
   */
  virtual void mouseReleaseEvent( QMouseEvent* event );
  /**
   * @brief Stop the pointer-driven velocity request when the pointer leaves the control pad.
   * @param event Unused by this implementation; retained by the declared interface.
   */
  virtual void leaveEvent( QEvent* event );
  /**
   * @brief Provide the preferred control-pad widget dimensions.
   * @return The result of `QSize( 150, 150 )`.
   */
  virtual QSize sizeHint() const { return QSize( 150, 150 ); }

Q_SIGNALS:
  /**
   * @brief Emit the requested linear/angular velocity and the pointer-held authorization flag.
   * @param[in] linear Requested forward speed in m/s before any downstream controller gating.
   * @param[in] angular Requested yaw rate in rad/s before any downstream controller gating.
   * @param[in] pressed Whether the pointer control is currently held by the operator.
   */
  void outputVelocity( float linear, float angular, bool pressed );

protected:
  /**
   * @brief Convert control-pad pixel coordinates into scaled linear and angular requests.
   * @param[in] x Pointer X coordinate in control-pad pixels.
   * @param[in] y Pointer Y coordinate in control-pad pixels.
   * @param[in] width Control-pad or image width in pixels for this coordinate conversion.
   * @param[in] height Control-pad or image height in pixels for this coordinate conversion.
   */
  void sendVelocitiesFromMouse( int x, int y, int width, int height );
  /**
   * @brief Clear the requested movement and notify the output interface of the stopped request.
   */
  void stop();

  float linear_velocity_;
  float angular_velocity_;
  float linear_scale_;
  float angular_scale_;
  float x_mouse_, y_mouse_;
  bool mouse_pressed_;
};

}

#endif // DRIVE_WIDGET_H
