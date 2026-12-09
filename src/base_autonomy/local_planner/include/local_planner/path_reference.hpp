/**
 * @file path_reference.hpp
 * @brief Path reference interfaces, state and value helpers.
 */
#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace local_planner {
/**
 * @brief Planar pose state and value representation used by this component.
 */
struct PlanarPose { double x, y, yaw; };

// Express a source-frame point in the fixed reference frame of the follower.
/**
 * @brief Express a source-frame point in the fixed reference frame of the follower.
 * @param[in] x X value in the representation given by `double x`.
 * @param[in] y Y value in the representation given by `double y`.
 * @param[in] source Source exposing `x`, `yaw`, `y`.
 * @param[in] reference Reference exposing `x`, `y`, `yaw`.
 * @return The computed values in the declared result-container order.
 */
inline std::array<double, 2> reframePoint(double x, double y,
                                         const PlanarPose& source,
                                         const PlanarPose& reference) {
  const double dx = source.x + std::cos(source.yaw)*x - std::sin(source.yaw)*y - reference.x;
  const double dy = source.y + std::sin(source.yaw)*x + std::cos(source.yaw)*y - reference.y;
  return {std::cos(reference.yaw)*dx + std::sin(reference.yaw)*dy,
          -std::sin(reference.yaw)*dx + std::cos(reference.yaw)*dy};
}

/**
 * @brief Check a measurement age against its configured valid interval.
 * @param[in] stamp Stamp value in the representation given by `int64_t stamp`.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @param[in] timeout Configured timeout in the duration type or units of this interface.
 * @return The result of `stamp > 0 && now >= stamp && double(now-stamp)*1e-9 <= timeout`.
 */
inline bool measurementFresh(int64_t stamp, int64_t now, double timeout) {
  return stamp > 0 && now >= stamp && double(now-stamp)*1e-9 <= timeout;
}

/**
 * @brief Set sub-threshold speed requests to zero without increasing larger requests.
 * @param[in] speed Speed value in the representation given by `double speed`.
 * @param[in] deadband Deadband value in the representation given by `double deadband`.
 * @return The result of `std::abs(speed) <= deadband ? 0. : speed`.
 */
inline double applySpeedDeadband(double speed, double deadband) {
  return std::abs(speed) <= deadband ? 0. : speed;
}

// Floor applies only to an existing approach request, before safety slowdown.
/**
 * @brief Floor applies only to an existing approach request, before safety slowdown.
 * @param[in] requested Requested value in the representation given by `double requested`.
 * @param[in] end_distance End distance value in the representation given by `double end_distance`.
 * @param[in] slow_distance Slow distance value in the representation given by `double
 *   slow_distance`.
 * @param[in] minimum Minimum value in the representation given by `double minimum`.
 * @return The `double` result computed from the accepted input values.
 */
inline double approachSpeed(double requested, double end_distance, double slow_distance, double minimum) {
  if (requested == 0.) return 0.;
  const double magnitude=std::abs(requested);
  const double slowed=magnitude*std::min(1.,std::max(0.,end_distance/slow_distance));
  return std::copysign(std::min(magnitude,std::max(minimum,slowed)),requested);
}

// Full normalized quaternion rotation of sensor-to-vehicle translation.
/**
 * @brief Full normalized quaternion rotation of sensor-to-vehicle translation.
 * @param[in] qx Qx value in the representation given by `double qx`.
 * @param[in] qy Qy value in the representation given by `double qy`.
 * @param[in] qz Qz value in the representation given by `double qz`.
 * @param[in] qw Qw value in the representation given by `double qw`.
 * @param[in] offset_x Offset x value in the representation given by `double offset_x`.
 * @param[in] offset_y Offset y value in the representation given by `double offset_y`.
 * @return The computed values in the declared result-container order.
 */
inline std::array<double, 3> vehicleOffset(double qx, double qy, double qz, double qw,
                                          double offset_x, double offset_y) {
  const double n = qx*qx+qy*qy+qz*qz+qw*qw;
  return {-(1-2*(qy*qy+qz*qz)/n)*offset_x - 2*(qx*qy-qz*qw)/n*offset_y,
          -2*(qx*qy+qz*qw)/n*offset_x - (1-2*(qx*qx+qz*qz)/n)*offset_y,
          -2*(qx*qz-qy*qw)/n*offset_x - 2*(qy*qz+qx*qw)/n*offset_y};
}
}  // namespace local_planner
