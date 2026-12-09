/**
 * @file preprocess.h
 * @brief Preprocess interfaces, state and value helpers.
 */
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "common_lib.h"

using namespace std;

/**
 * @def IS_VALID
 * @brief Test the legacy absolute-magnitude sentinel condition abs(a) > 1e8.
 * @param a Scalar expression checked against the decoder sentinel threshold.
 */
#define IS_VALID(a)  ((abs(a)>1e8) ? true : false)

typedef pcl::PointXYZINormal PointType;
typedef pcl::PointCloud<PointType> PointCloudXYZI;

/**
 * @brief Lid type states and diagnostic values.
 */
enum LID_TYPE{
  AVIA = 1, 
  VELO16, 
  OUST64, 
  HESAIxt32,
  UNILIDAR
}; //{1, 2, 3, 4}


/**
 * @brief Time unit states and diagnostic values.
 */
enum TIME_UNIT{
  SEC = 0, 
  MS = 1, 
  US = 2, 
  NS = 3
};
/**
 * @brief Feature states and diagnostic values.
 */
enum Feature{Nor, Poss_Plane, Real_Plane, Edge_Jump, Edge_Plane, Wire, ZeroPoint};
/**
 * @brief Surround states and diagnostic values.
 */
enum Surround{Prev, Next};
/**
 * @brief E jump states and diagnostic values.
 */
enum E_jump{Nr_nor, Nr_zero, Nr_180, Nr_inf, Nr_blind};

/**
 * @brief Orgtype state and value representation used by this component.
 */
struct orgtype
{
  double range;
  double dista; 
  double angle[2];
  double intersect;
  E_jump edj[2];
  Feature ftype;
  /**
   * @brief Construct orgtype from the supplied dependencies and initial configuration.
   */
  orgtype()
  {
    range = 0;
    edj[Prev] = Nr_nor;
    edj[Next] = Nr_nor;
    ftype = Nor;
    intersect = 2;
  }
};

namespace velodyne_ros {
  /**
   * @brief Registered LiDAR point layout with the enclosing sensor timing and channel fields.
   */
  struct EIGEN_ALIGN16 Point {
      PCL_ADD_POINT4D;
      float intensity;
      float time;
      uint16_t ring;
      EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}  // namespace velodyne_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(velodyne_ros::Point,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, intensity, intensity)
    (float, time, time)
    (std::uint16_t, ring, ring)
)

/**
 * @brief Unilidar Point Type
 */
namespace unilidar_ros {
/**
 * @brief Registered LiDAR point layout with the enclosing sensor timing and channel fields.
 */
struct Point
{
  PCL_ADD_POINT4D
  PCL_ADD_INTENSITY
  std::uint16_t ring;
  float time;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;
}
POINT_CLOUD_REGISTER_POINT_STRUCT(unilidar_ros::Point,
  (float, x, x)(float, y, y)(float, z, z)
  (float, intensity, intensity)
  (std::uint16_t, ring, ring)
  (float, time, time)
)


namespace hesai_ros {
  /**
   * @brief Registered LiDAR point layout with the enclosing sensor timing and channel fields.
   */
  struct EIGEN_ALIGN16 Point {
      PCL_ADD_POINT4D;
      float intensity;
      double timestamp;
      uint16_t ring;
      EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}  // namespace velodyne_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(hesai_ros::Point,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, intensity, intensity)
    (double, timestamp, timestamp)
    (std::uint16_t, ring, ring)
)

namespace ouster_ros {
  /**
   * @brief Registered LiDAR point layout with the enclosing sensor timing and channel fields.
   */
  struct EIGEN_ALIGN16 Point {
      PCL_ADD_POINT4D;
      float intensity;
      uint32_t t;
      uint16_t reflectivity;
      uint8_t  ring;
      uint16_t ambient;
      uint32_t range;
      EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}  // namespace ouster_ros

// clang-format off
POINT_CLOUD_REGISTER_POINT_STRUCT(ouster_ros::Point,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, intensity, intensity)
    // use std::uint32_t to avoid conflicting with pcl::uint32_t
    (std::uint32_t, t, t)
    (std::uint16_t, reflectivity, reflectivity)
    (std::uint8_t, ring, ring)
    (std::uint16_t, ambient, ambient)
    (std::uint32_t, range, range)
)

/**
 * @brief LiDAR-specific point decoding, timing and planar/edge feature extraction.
 */
class Preprocess
{
  public:
//   EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  /**
   * @brief Construct Preprocess from the supplied dependencies and initial configuration.
   */
  Preprocess();
  /**
   * @brief Release the resources owned by this Preprocess instance.
   */
  ~Preprocess();
  
  // void process(const livox_ros_driver::CustomMsg::ConstSharedPtr &msg, PointCloudXYZI::Ptr &pcl_out);
  /**
   * @brief Decode the selected LiDAR layout, normalize point timing to milliseconds and replace the
   *   surface-cloud output.
   * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
   *   callback.
   * @param[in,out] pcl_out Pcl out geometry in the coordinate system of the other supplied geometry
   *   values.
   */
  void process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, PointCloudXYZI::Ptr &pcl_out);
  /**
   * @brief Replace the LiDAR preprocessing feature and sampling settings.
   * @param[in] feat_en Unused by this implementation; retained by the declared interface.
   * @param[in] lid_type LiDAR layout selector from LID_TYPE.
   * @param[in] bld Minimum accepted sensor range in metres.
   * @param[in] pfilt_num Point decimation interval; the selected decoder retains every Nth eligible
   *   point.
   */
  void set(bool feat_en, int lid_type, double bld, int pfilt_num);

  // sensor_msgs::msg::PointCloud2::ConstSharedPtr pointcloud;
  PointCloudXYZI pl_full, pl_corn, pl_surf;
  PointCloudXYZI pl_buff[128]; //maximum 128 line lidar
  vector<orgtype> typess[128]; //maximum 128 line lidar
  float time_unit_scale; 
  int lidar_type, point_filter_num, N_SCANS, SCAN_RATE;
  int time_unit; 
  double blind;   
  bool given_offset_time;
  // ros::Publisher pub_full, pub_surf, pub_corn;
    

  private:
  // void avia_handler(const livox_ros_driver::CustomMsg::ConstSharedPtr &msg);
  /**
   * @brief Decode the Ouster cloud fields into the common filtered and timed surface-point
   *   representation.
   * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
   *   callback.
   */
  void oust64_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
  /**
   * @brief Decode the Velodyne cloud layout into the common timed point representation.
   * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
   *   callback.
   */
  void velodyne_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
  /**
   * @brief Decode the Unitree LiDAR cloud layout into the common timed point representation.
   * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
   *   callback.
   */
  void unilidar_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
  /**
   * @brief Decode the Hesai cloud layout into the common timed point representation.
   * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
   *   callback.
   */
  void hesai_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
  /**
   * @brief Classify points into the planar and edge feature sets used by preprocessing.
   * @param pl Pl geometry in the coordinate system of the other supplied geometry values.
   * @param[in,out] types Types elements in the ordering required by the declared container type.
   */
  void give_feature(PointCloudXYZI &pl, vector<orgtype> &types);
  /**
   * @brief Publish the preprocessed cloud with its supplied ROS measurement stamp.
   * @param[in,out] pl Pl exposing `height`, `width`.
   * @param[in] ct Ct value in the representation given by `const rclcpp::Time &ct`.
   */
  void pub_func(PointCloudXYZI &pl, const rclcpp::Time &ct);
  /**
   * @brief Evaluate whether the current point neighborhood supports a planar surface.
   * @param[in] pl Pl geometry in the coordinate system of the other supplied geometry values.
   * @param types Types elements in the ordering required by the declared container type.
   * @param[in] i I value checked against `pl.size`.
   * @param[in,out] i_nex I nex value checked against `i`, `pl.size`.
   * @param[in,out] curr_direct Curr direct exposing `setZero`, `normalize`.
   * @return The `int` result computed from the accepted input values.
   */
  int  plane_judge(const PointCloudXYZI &pl, vector<orgtype> &types, uint i, uint &i_nex, Eigen::Vector3d &curr_direct);
  /**
   * @brief Evaluate the smaller point neighborhood used by plane-feature classification.
   * @param[in] pl Pl geometry in the coordinate system of the other supplied geometry values.
   * @param types Types elements in the ordering required by the declared container type.
   * @param[in] i_cur I cur value in the representation given by `uint i_cur`.
   * @param i_nex I nex value in the representation given by `uint &i_nex`.
   * @param[in,out] curr_direct Curr direct geometry in the coordinate system of the other supplied
   *   geometry values.
   * @return True when the documented check or admission condition holds; false otherwise.
   */
  bool small_plane(const PointCloudXYZI &pl, vector<orgtype> &types, uint i_cur, uint &i_nex, Eigen::Vector3d &curr_direct);
  /**
   * @brief Check the local range discontinuity used by edge-feature classification.
   * @param[in] pl Unused by this implementation; retained by the declared interface.
   * @param types Types elements in the ordering required by the declared container type.
   * @param[in] i I value in the representation given by `uint i`.
   * @param[in] nor_dir Nor dir value in the representation given by `Surround nor_dir`.
   * @return True when the documented check or admission condition holds; false otherwise.
   */
  bool edge_jump_judge(const PointCloudXYZI &pl, vector<orgtype> &types, uint i, Surround nor_dir);
  
  int group_size;
  double disA, disB, inf_bound;
  double limit_maxmid, limit_midmin, limit_maxmin;
  double p2l_ratio;
  double jump_up_limit, jump_down_limit;
  double cos160;
  double edgea, edgeb;
  double smallp_intersect, smallp_ratio;
  double vx, vy, vz;
};
