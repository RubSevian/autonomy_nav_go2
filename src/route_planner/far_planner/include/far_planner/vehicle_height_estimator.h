/**
 * @file vehicle_height_estimator.h
 * @brief Vehicle height estimator interfaces, state and value helpers.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

// Height of the odometry origin above locally observed ground, not robot size.
// Only terrain already classified as free may supply samples. The nominal
// height bounds adaptation so a tabletop cannot silently become the floor.
/**
 * @brief Vehicle height estimator state and value representation used by this component.
 */
class VehicleHeightEstimator {
 public:
  /**
   * @brief Construct VehicleHeightEstimator from the supplied dependencies and initial
   *   configuration.
   * @param[in] nominal Nominal vehicle height and initial height estimate. Initializes
   *   `nominal_`, `height_`.
   */
  explicit VehicleHeightEstimator(float nominal) : nominal_(nominal), height_(nominal) {}

  /**
   * @brief Update this episode from the supplied measurements and return its current decision.
   * @param[in] samples Samples exposing `erase`.
   * @param[in] stamp Stamp value checked against `last_stamp_`.
   * @return True when the documented check or admission condition holds; false otherwise.
   */
  bool Update(std::vector<float> samples, double stamp) {
    samples.erase(std::remove_if(samples.begin(), samples.end(), [this](float h) {
      return !std::isfinite(h) || h < 0.10f || std::abs(h - nominal_) > 0.20f;
    }), samples.end());
    sample_count_ = samples.size();
    if (samples.size() < 16 || !std::isfinite(stamp)) return false;
    std::sort(samples.begin(), samples.end());
    // Lower ground-height quantile (upper odometry-to-ground distance quantile)
    // is less affected by isolated low obstacles labelled free by terrainAnalysis.
    const float candidate = samples[(samples.size() - 1) * 4 / 5];
    if (samples[(samples.size() - 1) * 4 / 5] - samples[(samples.size() - 1) / 5] > 0.15f)
      return false;
    if (initialized_ && stamp <= last_stamp_) return false;
    const float limit = initialized_ ? static_cast<float>(0.10 * std::min(stamp - last_stamp_, 1.0)) : 0.20f;
    height_ += std::max(-limit, std::min(candidate - height_, limit));
    last_stamp_ = stamp;
    initialized_ = true;
    return true;
  }

  /**
   * @brief Read height from the current stored state.
   * @return Current `height_` value.
   */
  float height() const { return height_; }
  /**
   * @brief Read initialized from the current stored state.
   * @return Current `initialized_` value.
   */
  bool initialized() const { return initialized_; }
  /**
   * @brief Read sample count from the current stored state.
   * @return Current `sample_count_` value.
   */
  std::size_t sample_count() const { return sample_count_; }

 private:
  float nominal_, height_;
  double last_stamp_ = 0.0;
  bool initialized_ = false;
  std::size_t sample_count_ = 0;
};
