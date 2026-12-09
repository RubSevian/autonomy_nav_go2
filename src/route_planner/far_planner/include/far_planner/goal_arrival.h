/**
 * @file goal_arrival.h
 * @brief Goal arrival interfaces, state and value helpers.
 */
#pragma once
#include <cmath>

namespace FARGoalArrival {
/**
 * @brief State states and diagnostic values.
 */
enum class State { APPROACHING, REQUESTED_REACHED, ADJUSTED_REACHED };

// One current vehicle pose and one XY tolerance for both planning and status.
// Graph-node positions and terrain height are not arrival measurements.
/**
 * @brief One current vehicle pose and one XY tolerance for both planning and status.
 *
 * @details One current vehicle pose and one XY tolerance for both planning and status. Graph-node
 *   positions and terrain height are not arrival measurements.
 * @param[in] x X value in the representation given by `double x`.
 * @param[in] y Y value in the representation given by `double y`.
 * @param[in] requested_x Requested x value in the representation given by `double requested_x`.
 * @param[in] requested_y Requested y value in the representation given by `double requested_y`.
 * @param[in] adjusted_x Adjusted x value in the representation given by `double adjusted_x`.
 * @param[in] adjusted_y Adjusted y value in the representation given by `double adjusted_y`.
 * @param[in] tolerance Tolerance value in the representation given by `double tolerance`.
 * @return The `State` result computed from the accepted input values.
 */
inline State Evaluate(double x, double y, double requested_x, double requested_y,
                      double adjusted_x, double adjusted_y, double tolerance) {
  if (!std::isfinite(x) || !std::isfinite(y) ||
      !std::isfinite(requested_x) || !std::isfinite(requested_y) ||
      !std::isfinite(adjusted_x) || !std::isfinite(adjusted_y) ||
      !std::isfinite(tolerance) || tolerance <= 0.) return State::APPROACHING;
  if (std::hypot(x-requested_x, y-requested_y) <= tolerance)
    return State::REQUESTED_REACHED;
  // Numerical identity threshold, not an additional arrival allowance.
  if (std::hypot(adjusted_x-requested_x, adjusted_y-requested_y) > 1.e-4 &&
      std::hypot(x-adjusted_x, y-adjusted_y) <= tolerance)
    return State::ADJUSTED_REACHED;
  return State::APPROACHING;
}
}  // namespace FARGoalArrival
