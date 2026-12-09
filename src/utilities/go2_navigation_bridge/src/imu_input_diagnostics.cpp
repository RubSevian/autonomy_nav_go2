/**
 * @file imu_input_diagnostics.cpp
 * @brief Imu input diagnostics component implementation and executable support.
 */
// Optional subscriber-only timing observer. No command publishers or clients.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <array>
#include <cstdint>
#include <ctime>
#include <iostream>
#include <fstream>
#include <string>
#include <cmath>
#include <algorithm>

/**
 * @brief Read the host monotonic clock in nanoseconds.
 * @return The result of `int64_t(t.tv_sec) * 1000000000 + t.tv_nsec`.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
static int64_t mono_ns() {
  timespec t{};
  if (clock_gettime(CLOCK_MONOTONIC, &t)) throw std::runtime_error("monotonic clock");
  return int64_t(t.tv_sec) * 1000000000 + t.tv_nsec;
}

/**
 * @brief Imu input diagnostics state and value representation used by this component.
 */
class ImuInputDiagnostics final : public rclcpp::Node {
 public:
  /**
   * @brief Construct ImuInputDiagnostics from the supplied dependencies and initial configuration.
   * @param[in] options ROS node options forwarded to the base node constructor. Initializes
   *   `Node`.
   * @throws std::runtime_error when its explicit validation or runtime guard fails.
   */
  explicit ImuInputDiagnostics(const rclcpp::NodeOptions &options)
      : Node("imu_input_diagnostics", options) {
    auto topic = declare_parameter<std::string>("raw_imu_topic", "/utlidar/imu");
    auto period = declare_parameter<double>("input_diagnostics_period_s", 1.0);
    auto depth = declare_parameter<int>("imu_subscription_depth", 64);
    if (!std::isfinite(period) || period < .5 || period > 10 || depth < 1)
      throw std::runtime_error("invalid IMU diagnostics configuration");
    rclcpp::SubscriptionOptions opts;
    opts.event_callbacks.message_lost_callback = [this](rclcpp::QOSMessageLostInfo &info) {
      lost_events_ += info.total_count_change;
    };
    subscription_ = create_subscription<sensor_msgs::msg::Imu>(
        topic, rclcpp::SensorDataQoS().keep_last(depth),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr msg, const rclcpp::MessageInfo &info) {
          const auto now = mono_ns();
          if (last_callback_) max_gap_ = std::max(max_gap_, now - last_callback_);
          last_callback_ = now;
          const auto second = now / 1000000000;
          auto &bucket = buckets_[second % buckets_.size()];
          if (bucket.second != second) bucket = Bucket{second, 0};
          ++bucket.count;
          ++count_;
          const int64_t stamp = int64_t(msg->header.stamp.sec) * 1000000000
              + msg->header.stamp.nanosec;
          if (last_header_) {
            max_header_gap_ = std::max(max_header_gap_, stamp - last_header_);
            regressions_ += stamp < last_header_;
            repeats_ += stamp == last_header_;
          }
          last_header_ = stamp;
          const auto &rmw = info.get_rmw_message_info();
          source_ = rmw.source_timestamp;
          received_ = rmw.received_timestamp;
          publication_sequence_ = rmw.publication_sequence_number;
          reception_sequence_ = rmw.reception_sequence_number;
        }, opts);
    started_ = mono_ns();
    timer_ = create_wall_timer(std::chrono::duration<double>(period), [this] { report(); });
  }

 private:
  /**
   * @brief Bucket state and value representation used by this component.
   */
  struct Bucket {int64_t second = -1; uint64_t count = 0;};
  /**
   * @brief Publish or write the currently accumulated diagnostics.
   */
  void report() {
    const auto now = mono_ns();
    std::cout << "IMU_INPUT_DIAGNOSTICS {\"snapshot_mono_ns\":" << now
              << ",\"interval_start_ns\":" << started_ << ",\"count\":" << count_
              << ",\"interval_count\":" << count_ - previous_count_
              << ",\"callback_gap_max_ns\":" << max_gap_
              << ",\"last_callback_mono_ns\":" << last_callback_
              << ",\"source_gap_max_ns\":" << max_header_gap_
              << ",\"source_last_ns\":" << last_header_
              << ",\"source_regressions\":" << regressions_
              << ",\"source_repeats\":" << repeats_
              << ",\"rmw_source_timestamp\":" << source_
              << ",\"rmw_received_timestamp\":" << received_
              << ",\"publication_sequence\":" << publication_sequence_
              << ",\"reception_sequence\":" << reception_sequence_
              << ",\"dds_reported_lost\":" << lost_events_
              << ",\"buckets\":[";
    bool comma = false;
    for (const auto &bucket : buckets_) {
      if (bucket.second < 0) continue;
      if (comma) std::cout << ',';
      comma = true;
      std::cout << "{\"mono_second\":" << bucket.second << ",\"count\":" << bucket.count << '}';
    }
    std::cout << "]";
    // Sampled once per report, never per IMU; unavailable stays explicit.
    std::ifstream sched("/proc/thread-self/schedstat");
    uint64_t runtime = 0, wait = 0, slices = 0;
    if (sched >> runtime >> wait >> slices)
      std::cout << ",\"scheduler\":{\"runtime_ns\":" << runtime
                << ",\"runqueue_wait_ns\":" << wait << ",\"timeslices\":" << slices << '}';
    else std::cout << ",\"scheduler\":null";
    std::cout << '}' << std::endl;
    previous_count_ = count_;
    started_ = now;
    max_gap_ = max_header_gap_ = 0;
  }
  std::array<Bucket, 8> buckets_{};
  uint64_t count_ = 0, previous_count_ = 0, publication_sequence_ = 0, reception_sequence_ = 0;
  int64_t started_ = 0, last_callback_ = 0, max_gap_ = 0, last_header_ = 0;
  int64_t max_header_gap_ = 0, regressions_ = 0, repeats_ = 0;
  int64_t source_ = 0, received_ = 0, lost_events_ = 0;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

/**
 * @brief Initialize this executable and run the ImuInputDiagnostics component with its configured
 *   interfaces.
 * @param[in] argc Number of command-line arguments, including the executable name.
 * @param argv Command-line argument vector; mode and configuration choices are parsed by this
 *   executable.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::NodeOptions options;
    options.enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false);
    options.parameter_overrides({rclcpp::Parameter("start_type_description_service", false)});
    auto node = std::make_shared<ImuInputDiagnostics>(options);
    rclcpp::spin(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "IMU diagnostics failed: " << error.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
}
