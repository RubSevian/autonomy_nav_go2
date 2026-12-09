/**
 * @file stage_timing.hpp
 * @brief Stage timing interfaces, state and value helpers.
 */
#pragma once
#include <algorithm>
#include <cstdint>
#include <ostream>
#include <time.h>

namespace point_lio {
// Single executor thread only. Constant storage; no per-point instrumentation.
/**
 * @brief Wall/CPU stage accumulators exported for Point-LIO timing diagnostics.
 */
struct StageTiming {
  std::uint64_t count = 0;
  double wall_sum_ms = 0, cpu_sum_ms = 0, wall_max_ms = 0, cpu_max_ms = 0;
  /**
   * @brief Accumulate one wall-time/CPU-time diagnostic sample.
   * @param[in] wall Wall value in the representation given by `double wall`.
   * @param[in] cpu Cpu value in the representation given by `double cpu`.
   */
  void Add(double wall, double cpu) {
    ++count;
    wall_sum_ms += wall; cpu_sum_ms += cpu;
    wall_max_ms = std::max(wall_max_ms, wall);
    cpu_max_ms = std::max(cpu_max_ms, cpu);
  }
  /**
   * @brief Serialize the retained diagnostic counters as JSON fields.
   * @param out Out value in the representation given by `std::ostream& out`.
   */
  void Json(std::ostream& out) const {
    out << "{\"count\":" << count << ",\"wall_sum_ms\":" << wall_sum_ms
        << ",\"cpu_sum_ms\":" << cpu_sum_ms << ",\"wall_max_ms\":" << wall_max_ms
        << ",\"cpu_max_ms\":" << cpu_max_ms << "}";
  }
};
/**
 * @brief Stage timer state and value representation used by this component.
 */
class StageTimer {
 public:
  /**
   * @brief Construct StageTimer from the supplied dependencies and initial configuration.
   * @param stage Accumulator receiving the wall and CPU measurements for this scoped interval.
   *   Initializes `stage_`.
   */
  explicit StageTimer(StageTiming& stage) : stage_(&stage) { Start(); }
  /**
   * @brief Release the resources owned by this StageTimer instance.
   */
  ~StageTimer() { Stop(); }
  StageTimer(const StageTimer&) = delete;
  StageTimer& operator=(const StageTimer&) = delete;
  /**
   * @brief Close the current timing span and begin timing the next processing stage.
   * @param stage Stage value in the representation given by `StageTiming& stage`.
   */
  void Next(StageTiming& stage) { Stop(); stage_ = &stage; Start(); }
  /**
   * @brief Stop the owned activity and release its pending work through the existing shutdown path.
   */
  void Stop() {
    if (!stage_) return;
    const auto wall = Read(CLOCK_MONOTONIC), cpu = Read(CLOCK_THREAD_CPUTIME_ID);
    stage_->Add((wall - wall_) / 1.e6, (cpu - cpu_) / 1.e6);
    stage_ = nullptr;
  }
 private:
  /**
   * @brief Read the current accepted data through this transport or snapshot interface.
   * @param[in] clock Clock value in the representation given by `clockid_t clock`.
   * @return The result of `value.tv_sec * 1000000000LL + value.tv_nsec`.
   */
  static std::int64_t Read(clockid_t clock) {
    timespec value{};
    clock_gettime(clock, &value);
    return value.tv_sec * 1000000000LL + value.tv_nsec;
  }
  /**
   * @brief Start a new owned operation after its supplied inputs have been validated.
   */
  void Start() { wall_ = Read(CLOCK_MONOTONIC); cpu_ = Read(CLOCK_THREAD_CPUTIME_ID); }
  StageTiming* stage_;
  std::int64_t wall_, cpu_;
};
}
