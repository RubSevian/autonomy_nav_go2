/**
 * @file unicycle_follower.hpp
 * @brief Unicycle follower interfaces, state and value helpers.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <string>

#include "local_planner/narrow_passage.hpp"

namespace local_planner {

/**
 * @brief Body target state and value representation used by this component.
 */
struct BodyTarget { double x = 0.0; double y = 0.0; };

/**
 * @brief Express a target in the current body frame for local path following.
 * @param[in] dx_ref Dx ref value in the representation given by `double dx_ref`.
 * @param[in] dy_ref Dy ref value in the representation given by `double dy_ref`.
 * @param[in] theta Theta value in the representation given by `double theta`.
 * @return The `BodyTarget` result computed from the accepted input values.
 */
inline BodyTarget targetInCurrentBody(double dx_ref, double dy_ref, double theta) {
  return {std::cos(theta) * dx_ref + std::sin(theta) * dy_ref,
          -std::sin(theta) * dx_ref + std::cos(theta) * dy_ref};
}

/**
 * @brief Compute the planar pure-pursuit curvature for a body-frame target.
 * @param[in] target Target value or geometry evaluated by this operation; frame and ordering follow
 *   the declared type.
 * @param[in] epsilon Epsilon value in the representation given by `double epsilon`.
 * @return The result of `distance_sq <= epsilon ? 0.0 : 2.0 * target.y / distance_sq`.
 */
inline double purePursuitCurvature(const BodyTarget& target, double epsilon = 1.0e-6) {
  const double distance_sq = target.x * target.x + target.y * target.y;
  return distance_sq <= epsilon ? 0.0 : 2.0 * target.y / distance_sq;
}

/**
 * @brief Clamp a yaw-rate request to the configured angular-speed bound.
 * @param[in] yaw_rate Yaw rate value in the representation given by `double yaw_rate`.
 * @param[in] max_abs_yaw_rate Max abs yaw rate value in the representation given by `double
 *   max_abs_yaw_rate`.
 * @return The result of `std::max(-max_abs_yaw_rate, std::min(yaw_rate, max_abs_yaw_rate))`.
 */
inline double clampYawRate(double yaw_rate, double max_abs_yaw_rate) {
  return std::max(-max_abs_yaw_rate, std::min(yaw_rate, max_abs_yaw_rate));
}

/**
 * @brief Estimate the local path direction from neighboring path samples.
 * @param[in] previous Previous exposing `y`, `x`.
 * @param[in] next Next exposing `y`, `x`.
 * @return The result of `std::atan2(next.y - previous.y, next.x - previous.x)`.
 */
inline double localPathTangent(const BodyTarget& previous, const BodyTarget& next) {
  return std::atan2(next.y - previous.y, next.x - previous.x);
}

/**
 * @brief Separate enter/exit heading thresholds for local rotate-in-place control.
 */
class RotateInPlaceHysteresis {
 public:
  /**
   * @brief Construct RotateInPlaceHysteresis from the supplied dependencies and initial
   *   configuration.
   * @param[in] enter Heading threshold for entering rotation in place. Initializes `enter_`.
   * @param[in] exit Heading threshold for leaving rotation in place. Initializes `exit_`.
   */
  RotateInPlaceHysteresis(double enter, double exit) : enter_(enter), exit_(exit) {}
  /**
   * @brief Update the retained state from the supplied measurement.
   * @param[in] heading_error Heading error value in the representation given by `double
   *   heading_error`.
   * @return Current `active_` value.
   */
  bool update(double heading_error) {
    const double magnitude = std::abs(heading_error);
    if (!active_ && magnitude > enter_) active_ = true;
    else if (active_ && magnitude < exit_) active_ = false;
    return active_;
  }
  /**
   * @brief Read active from the current stored state.
   * @return Current `active_` value.
   */
  bool active() const { return active_; }
 private:
  double enter_;
  double exit_;
  bool active_ = false;
};

/**
 * @brief Unicycle command state and value representation used by this component.
 */
struct UnicycleCommand {
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  bool rotate_in_place = false;
  bool saturated = false;
};

/**
 * @brief Construct bounded forward/yaw requests for the unicycle motion model.
 * @param[in] target_speed Target speed value in the representation given by `double target_speed`.
 * @param[in] target Target value or geometry evaluated by this operation; frame and ordering follow
 *   the declared type.
 * @param[in] heading_error Heading error value in the representation given by `double
 *   heading_error`.
 * @param[in] rotate_in_place Whether rotate in place is selected for this operation.
 * @param[in] rotate_gain Rotate gain value in the representation given by `double rotate_gain`.
 * @param[in] max_yaw_rate Max yaw rate value in the representation given by `double max_yaw_rate`.
 * @return Current `command` value.
 */
inline UnicycleCommand makeUnicycleCommand(double target_speed, const BodyTarget& target,
                                            double heading_error, bool rotate_in_place,
                                            double rotate_gain, double max_yaw_rate) {
  UnicycleCommand command;
  command.rotate_in_place = rotate_in_place || target.x <= 0.0;
  const double requested = command.rotate_in_place ? rotate_gain * heading_error
      : target_speed * purePursuitCurvature(target);
  command.wz = clampYawRate(requested, max_yaw_rate);
  command.saturated = std::abs(command.wz - requested) > 1.0e-9;
  command.vx = command.rotate_in_place ? 0.0 : std::max(0.0, target_speed);
  command.vy = 0.0;
  return command;
}

/**
 * @brief Check whether the requested local follower motion model is supported.
 * @param[in] model Model text used by this operation.
 * @return The result of `model == "holonomic" || model == "unicycle"`.
 */
inline bool validMotionModel(const std::string& model) {
  return model == "holonomic" || model == "unicycle";
}

}  // namespace local_planner
