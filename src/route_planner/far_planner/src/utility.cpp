/**
 * @file utility.cpp
 * @brief Utility component implementation and executable support.
 */
/*
 * FAR Planner
 * Copyright (C) 2021 Fan Yang - All rights reserved
 * fanyang2@andrew.cmu.edu,   
 */



#include "far_planner/utility.h"

/***************************************************************************************/

/**
 * @brief ************************************************************************************.
 * @param[in] point_cloud Point cloud exposing `points`.
 * @param[in] leaf_size Leaf size exposing `x`, `y`, `z`.
 */
void FARUtil::FilterCloud(const PointCloudPtr& point_cloud, const Eigen::Vector3d& leaf_size) {
  // Reject malformed sensor points. Range selection belongs to the terrain
  // pipeline; an absolute world-coordinate clip would corrupt a valid map.
  if (!point_cloud || point_cloud->empty()) return;
  pcl::PointCloud<PCLPoint> valid_cloud;
  valid_cloud.reserve(point_cloud->size());
  for (const auto &p : point_cloud->points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    valid_cloud.push_back(p);
  }
  if (valid_cloud.empty()) { point_cloud->clear(); return; }
  pcl::PointCloud<PCLPoint> filter_rs_cloud;
  pcl::VoxelGrid<PCLPoint> vg;
  PointCloudPtr input(new pcl::PointCloud<PCLPoint>(std::move(valid_cloud)));
  vg.setInputCloud(input);
  vg.setLeafSize(std::max(leaf_size.x(), 1e-3),
                 std::max(leaf_size.y(), 1e-3),
                 std::max(leaf_size.z(), 1e-3));
  vg.filter(filter_rs_cloud);
  *point_cloud = filter_rs_cloud;
}

/**
 * @brief Filter cloud.
 * @param[in] point_cloud Point cloud geometry in the coordinate system of the other supplied
 *   geometry values.
 * @param[in] leaf_size Leaf size value in the representation given by `const float& leaf_size`.
 */
void FARUtil::FilterCloud(const PointCloudPtr& point_cloud, const float& leaf_size) {
  // filter point cloud with constant leaf size 0.2m
  const Eigen::Vector3d leaf(leaf_size, leaf_size, leaf_size);
  FilterCloud(point_cloud, leaf);
}

/**
 * @brief Remove nan inf points.
 * @param[in] cloudInOut Cloud in out exposing `points`.
 */
void FARUtil::RemoveNanInfPoints(const PointCloudPtr& cloudInOut) {
  pcl::PointCloud<PCLPoint> temp_cloud;
  temp_cloud.resize(cloudInOut->points.size());
  std::size_t idx = 0;
  for (const auto& p : cloudInOut->points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      if (FARUtil::IsDebug) std::cout << "FARUtil: nan or inf point detected." <<std::endl;
      continue;
    }
    temp_cloud.points[idx] = p;
    idx ++;
  }
  temp_cloud.points.resize(idx);
  *cloudInOut = temp_cloud;
}

/**
 * @brief Copy Cartesian coordinates and intensity into a PCL point.
 * @param[in] point Point exposing `x`, `y`, `z`, `intensity`.
 * @return Current `pcl_point` value.
 */
PCLPoint FARUtil::Point3DToPCLPoint(const Point3D& point) {
  PCLPoint pcl_point;
  pcl_point.x = point.x;
  pcl_point.y = point.y;
  pcl_point.z = point.z;
  pcl_point.intensity = point.intensity;
  return pcl_point;
}

/**
 * @brief Extract new obs point cloud.
 * @param[in] cloudIn Cloud in geometry in the coordinate system of the other supplied geometry
 *   values.
 * @param[in] cloudRefer Cloud refer geometry in the coordinate system of the other supplied
 *   geometry values.
 * @param[in] cloudNew Cloud new exposing `points`.
 */
void FARUtil::ExtractNewObsPointCloud(const PointCloudPtr& cloudIn,
                                      const PointCloudPtr& cloudRefer,
                                      const PointCloudPtr& cloudNew)
{
  PointCloudPtr temp_new_cloud(new pcl::PointCloud<PCLPoint>());
  FARUtil::ResetCloudIntensity(cloudIn, false);
  FARUtil::ResetCloudIntensity(cloudRefer, true);
  cloudNew->clear(), temp_new_cloud->clear();
  *temp_new_cloud = *cloudIn + *cloudRefer;
  FARUtil::FilterCloud(temp_new_cloud, FARUtil::kLeafSize * 2.0);
  for (const auto& p : temp_new_cloud->points) {
    if (p.intensity < FARUtil::kNewPIThred) {
      cloudNew->points.push_back(p);
    } 
  }
}

/**
 * @brief Reset cloud intensity.
 * @param[in] cloudIn Cloud in exposing `points`.
 * @param[in] isHigh Whether is high is selected for this operation.
 */
void FARUtil::ResetCloudIntensity(const PointCloudPtr& cloudIn, const bool isHigh) {
  const float kValue = isHigh? 255.0 : 0.0;
  for (std::size_t i=0; i<cloudIn->size(); i++) {
    cloudIn->points[i].intensity = kValue;
  }
}

/**
 * @brief Reset cloud intensity with time.
 * @param[in] cloudInOut Cloud in out exposing `points`.
 * @param[in] nh ROS node handle used to create the component interfaces and load its parameters.
 */
void FARUtil::ResetCloudIntensityWithTime(const PointCloudPtr& cloudInOut, const rclcpp::Node::SharedPtr nh) {
  const float curTime = nh->now().seconds() - FARUtil::systemStartTime;
  for (std::size_t i=0; i<cloudInOut->size(); i++) {
    cloudInOut->points[i].intensity = curTime;
  }
}


/**
 * @brief Crop pcl cloud.
 * @param[in] cloudIn Cloud in exposing `points`.
 * @param[in] cloudCropped Cloud cropped exposing `resize`, `points`.
 * @param[in] centriod Centriod geometry in the coordinate system of the other supplied geometry
 *   values.
 * @param[in] range Range value in the representation given by `const float& range`.
 */
void FARUtil::CropPCLCloud(const PointCloudPtr& cloudIn,
                          const PointCloudPtr& cloudCropped,
                          const Point3D& centriod,
                          const float& range) 
{
  const std::size_t cloud_size = cloudIn->size();
  std::size_t idx = 0;
  cloudCropped->clear(), cloudCropped->resize(cloud_size);
  for (const auto& p : cloudIn->points) {
    if ((centriod - p).norm() < range) {
      cloudCropped->points[idx] = p;
      idx ++;
    }
  }
  cloudCropped->resize(idx);
}

/**
 * @brief Crop pcl cloud.
 * @param[in] cloudInOut Cloud in out geometry in the coordinate system of the other supplied
 *   geometry values.
 * @param[in] centriod Centriod geometry in the coordinate system of the other supplied geometry
 *   values.
 * @param[in] range Range value in the representation given by `const float& range`.
 */
void FARUtil::CropPCLCloud(const PointCloudPtr& cloudInOut,
                          const Point3D& centriod,
                          const float& range) 
{
  PointCloudPtr temp_crop_ptr(new pcl::PointCloud<PCLPoint>());
  FARUtil::CropPCLCloud(cloudInOut, temp_crop_ptr, centriod, range);
  *cloudInOut = *temp_crop_ptr;
}

/**
 * @brief Crop cloud within height.
 * @param[in] cloudInOut Cloud in out exposing `points`.
 * @param[in] height Physical height used by the supplied geometry; units follow the surrounding
 *   coordinate values.
 */
void FARUtil::CropCloudWithinHeight(const PointCloudPtr& cloudInOut, const float& height) {
  pcl::PointCloud<PCLPoint> temp_cloud;
  temp_cloud.resize(cloudInOut->points.size());
  std::size_t idx = 0;
  for (const auto& p : cloudInOut->points) {
    if (!FARUtil::IsPointInToleratedHeight(p, height)) continue;
    temp_cloud.points[idx] = p;
    idx ++;
  }
  temp_cloud.points.resize(idx);
  *cloudInOut = temp_cloud;
}

/**
 * @brief Transform a nonempty cloud in place using the latest available transform between the named
 *   frames.
 * @param[in] from_frame_id From frame id text used by this operation.
 * @param[in] to_frame_id To frame id text used by this operation.
 * @param[in] tf_buffer Tf buffer exposing `lookupTransform`.
 * @param[in] cloudInOut Cloud in out geometry in the coordinate system of the other supplied
 *   geometry values.
 */
void FARUtil::TransformPCLFrame(const std::string& from_frame_id,
                                const std::string& to_frame_id,
                                const std::shared_ptr<tf2_ros::Buffer>& tf_buffer,
                                const PointCloudPtr& cloudInOut) {
    if (cloudInOut->empty()) return;

    sensor_msgs::msg::PointCloud2 sensor_cloud;
    pcl::toROSMsg(*cloudInOut, sensor_cloud);

    geometry_msgs::msg::TransformStamped transformStamped;
    try {
        transformStamped = tf_buffer->lookupTransform(to_frame_id, from_frame_id,
                                                      tf2::TimePointZero);
    } catch (tf2::TransformException &ex) {
        throw ex;
    }

    tf2::doTransform(sensor_cloud, sensor_cloud, transformStamped);

    pcl::fromROSMsg(sensor_cloud, *cloudInOut);
}

/**
 * @brief Transform one Cartesian point in place, retaining its input coordinates if TF lookup
 *   fails.
 * @param[in] from_frame_id From frame id text used by this operation.
 * @param[in] to_frame_id To frame id text used by this operation.
 * @param[in] tf_buffer Tf buffer exposing `transform`.
 * @param[in,out] point Point exposing `x`, `y`, `z`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool FARUtil::TransformPoint3DFrame(const std::string& from_frame_id,
                                    const std::string& to_frame_id,
                                    const std::shared_ptr<tf2_ros::Buffer>& tf_buffer,
                                    Point3D& point) {
    geometry_msgs::msg::PointStamped pointIn, pointOut;
    pointIn.point = FARUtil::Point3DToGeoMsgPoint(point);
    
    pointIn.header.frame_id = from_frame_id;

    try {
        tf_buffer->transform(pointIn, pointOut, to_frame_id);
    } catch (tf2::TransformException &ex) {
        return false;
    }

    point.x = pointOut.point.x;
    point.y = pointOut.point.y;
    point.z = pointOut.point.z;
    return true;
}

/**
 * @brief Check whether same frame id holds for the supplied state.
 * @param[in] cur_frame Cur frame exposing `substr`.
 * @param[in] ref_frame Ref frame exposing `substr`.
 * @return The result of `str1 == str2`.
 */
bool FARUtil::IsSameFrameID(const std::string& cur_frame, const std::string& ref_frame) {
  std::string str1 = cur_frame;
  std::string str2 = ref_frame;
  if (!cur_frame.empty() && cur_frame[0] == '/') str1 = cur_frame.substr(1);
  if (!ref_frame.empty() && ref_frame[0] == '/') str2 = ref_frame.substr(1);
  return str1 == str2;
}

/**
 * @brief Convert cloud to pcl.
 * @param[in] point_stack Point stack geometry in the coordinate system of the other supplied
 *   geometry values.
 * @param[in] point_cloud_ptr Point cloud ptr exposing `points`.
 */
void FARUtil::ConvertCloudToPCL(const PointStack& point_stack, 
                               const PointCloudPtr& point_cloud_ptr) 
{
  point_cloud_ptr->clear();
  point_cloud_ptr->points.resize(point_stack.size());
  std::size_t i = 0;
  for (const auto& p : point_stack) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.x)) {
      if (FARUtil::IsDebug) std::cout << "FARUtil: nan or inf point detected." << std::endl;
      continue;
    }
    PCLPoint point;
    point.x = p.x;
    point.y = p.y;
    point.z = p.z;
    point.intensity = p.intensity;
    point_cloud_ptr->points[i] = point;
    i++;
  }
}

/**
 * @brief Copy Cartesian coordinates into a ROS geometry point message.
 * @param[in] point Point exposing `x`, `y`, `z`.
 * @return Current `p` value.
 */
geometry_msgs::msg::Point FARUtil::Point3DToGeoMsgPoint(const Point3D& point) {
  geometry_msgs::msg::Point p;
  p.x = point.x;
  p.y = point.y;
  p.z = point.z;
  return p;
}

/**
 * @brief Extract free and obs cloud.
 * @param[in] newCloudIn New cloud in exposing `points`.
 * @param[in] freeCloudOut Free cloud out exposing `resize`, `points`.
 * @param[in] obsCloudOut Obs cloud out exposing `resize`, `points`.
 */
void FARUtil::ExtractFreeAndObsCloud(const PointCloudPtr& newCloudIn,
                                    const PointCloudPtr& freeCloudOut,
                                    const PointCloudPtr& obsCloudOut) 
{
  // pre-process cloud
  freeCloudOut->clear(), obsCloudOut->clear();
  const std::size_t cloud_size = newCloudIn->size();
  freeCloudOut->resize(cloud_size), obsCloudOut->resize(cloud_size);
  std::size_t free_idx = 0;
  std::size_t obs_idx = 0;
  // iteratte through points
  for (const auto& p : newCloudIn->points) {
    if (p.intensity < FARUtil::kFreeZ) {
      freeCloudOut->points[free_idx] = p;
      free_idx ++;
    } else {
      obsCloudOut->points[obs_idx] = p;
      obs_idx ++;
    }
  } 
  freeCloudOut->resize(free_idx), obsCloudOut->resize(obs_idx);
}

/**
 * @brief Update kd trees.
 * @param[in] newObsCloudIn New obs cloud in geometry in the coordinate system of the other supplied
 *   geometry values.
 */
void FARUtil::UpdateKdTrees(const PointCloudPtr& newObsCloudIn) 
{
  if (!newObsCloudIn->empty()) {
    FARUtil::kdtree_new_cloud_->setInputCloud(newObsCloudIn);
  } else {
    FARUtil::ClearKdTree(newObsCloudIn, FARUtil::kdtree_new_cloud_);
  }
}

/**
 * @brief Clear kd tree.
 * @param[in] cloud_ptr Cloud ptr exposing `resize`, `points`.
 * @param[in] kdTree_ptr Kd tree ptr exposing `setInputCloud`.
 */
void FARUtil::ClearKdTree(const PointCloudPtr& cloud_ptr,
                          const PointKdTreePtr& kdTree_ptr) {
  PCLPoint temp_p;
  temp_p.x = temp_p.y = temp_p.z = 0.0f;
  cloud_ptr->resize(1), cloud_ptr->points[0] = temp_p;
  kdTree_ptr->setInputCloud(cloud_ptr);
}

/**
 * @brief Check whether point near new points holds for the supplied state.
 * @param[in] p P geometry in the coordinate system of the other supplied geometry values.
 * @param[in] is_creation Whether is creation is selected for this operation.
 * @return The result of `(near_c > counter_limit) ? true : false`.
 */
bool FARUtil::IsPointNearNewPoints(const Point3D& p, const bool& is_creation) {
  const int near_c = FARUtil::PointInNewCounter(p, FARUtil::kMatchDist);
  const int counter_limit = is_creation ? std::round(FARUtil::KNewPointC / 2.0f) : FARUtil::KNewPointC;
  return (near_c > counter_limit) ? true : false;
}

/**
 * @brief Count radius neighbors of a finite Cartesian point in the supplied search tree.
 * @param[in] p P exposing `x`, `y`, `z`.
 * @param[in] radius Radius value in the representation given by `const float& radius`.
 * @param[in] KdTree Kd tree exposing `radiusSearch`.
 * @return The `std::size_t` result computed from the accepted input values.
 */
std::size_t FARUtil::PointInXCounter(const Point3D& p,
                                     const float& radius,
                                     const PointKdTreePtr& KdTree) 
{
  std::vector<int> pointSearchInd;
  std::vector<float> pointSearchSqDis;
  PCLPoint pcl_p;
  pcl_p.x = p.x, pcl_p.y = p.y, pcl_p.z = p.z;
  if (!std::isfinite(pcl_p.x) || !std::isfinite(pcl_p.y) || !std::isfinite(pcl_p.z)) {
    return 0;
  }
  KdTree->radiusSearch(pcl_p, radius, pointSearchInd, pointSearchSqDis);
  return pointSearchInd.size();
}

/**
 * @brief Count radius neighbors of a point in the current newly observed cloud.
 * @param[in] p P geometry in the coordinate system of the other supplied geometry values.
 * @param[in] radius Radius value in the representation given by `const float& radius`.
 * @return The result of `FARUtil::PointInXCounter(p, radius, FARUtil::kdtree_new_cloud_)`.
 */
std::size_t FARUtil::PointInNewCounter(const Point3D& p, const float& radius) {
  return FARUtil::PointInXCounter(p, radius, FARUtil::kdtree_new_cloud_);
}

/**
 * @brief Copy a cloud onto the XY plane and optionally downsample the flattened result.
 * @param[in] cloudIn Cloud in geometry in the coordinate system of the other supplied geometry
 *   values.
 * @param[in] cloudFlat Cloud flat exposing `points`.
 * @param[in] is_downsample Whether is downsample is selected for this operation.
 */
void FARUtil::Flat3DPointCloud(const PointCloudPtr& cloudIn, 
                              const PointCloudPtr& cloudFlat,
                              const bool& is_downsample) 
{
  cloudFlat->clear();
  pcl::copyPointCloud(*cloudIn, *cloudFlat);
  const std::size_t cloud_size = cloudFlat->size();
  for (std::size_t i=0; i<cloud_size; i++) {
    cloudFlat->points[i].z = 0.0;
  }
  if (is_downsample) {
    FARUtil::FilterCloud(cloudFlat, FARUtil::kLeafSize);
  }
}

/**
 * @brief Compute the wrapped index used for cyclic polygon traversal.
 * @param[in] a A value in the representation given by `const int& a`.
 * @param[in] b B value in the representation given by `const int& b`.
 * @return The result of `(b + (a % b)) % b`.
 */
int FARUtil::Mod(const int& a, const int& b) {
  return (b + (a % b)) % b;
}

/**
 * @brief Remove every occurrence of the specified navigation-node pointer from the retained stack.
 * @param[in] node_ptr Graph node used as node ptr in the connectivity or route calculation.
 * @param[in,out] node_stack Node stack exposing `erase`.
 */
void FARUtil::EraseNodeFromStack(const NavNodePtr& node_ptr,
                                 NodePtrStack& node_stack) {
  for (auto it = node_stack.begin(); it != node_stack.end(); it++) {
    if (*it  == node_ptr) {
      node_stack.erase(it--);
    }
  }
}

/**
 * @brief Check whether same point3 d holds for the supplied state.
 * @param[in] p1 P1 geometry in the coordinate system of the other supplied geometry values.
 * @param[in] p2 P2 geometry in the coordinate system of the other supplied geometry values.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool FARUtil::IsSamePoint3D(const Point3D& p1, const Point3D& p2) {
  if ((p2 - p1).norm() < FARUtil::kEpsilon) {
    return true;
  }
  return false;
}

/**
 * @brief Replace the configured difference.
 * @param v1 V1 elements in the ordering required by the declared container type.
 * @param v2 V2 elements in the ordering required by the declared container type.
 * @param[in,out] diff Diff elements in the ordering required by the declared container type.
 */
void FARUtil::SetDifference(std::vector<int>& v1, std::vector<int>& v2, std::vector<int>& diff) {
  std::sort(v1.begin(), v1.end());
  std::sort(v2.begin(), v2.end());
  diff.clear();
  std::set_difference(v1.begin(), v1.end(), v2.begin(), v2.end(), std::inserter(diff, diff.begin()));
}

/**
 * @brief Expand angular noise when needed to cover the permitted lateral displacement at this
 *   distance.
 * @param[in] dist Dist value in the representation given by `const float& dist`.
 * @param[in] max_shift_dist Max shift dist value in the representation given by `const float&
 *   max_shift_dist`.
 * @param[in] angle_noise Angle noise value in the representation given by `const float&
 *   angle_noise`.
 * @return Current `margin_angle_noise` value.
 */
float FARUtil::MarginAngleNoise(const float& dist, const float& max_shift_dist, const float& angle_noise) {
  float margin_angle_noise = angle_noise;
  if (dist * sin(margin_angle_noise) < max_shift_dist) {
    margin_angle_noise = std::asin(max_shift_dist / std::max(dist, max_shift_dist));
  }
  return margin_angle_noise;
}

/**
 * @brief Check whether out reduced dirs holds for the supplied state.
 * @param[in] diff_p Diff p exposing `normalize_flat`, `norm_flat`.
 * @param[in] surf_dirs Surf dirs exposing `second`, `first`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool FARUtil::IsOutReducedDirs(const Point3D& diff_p,
                               const PointPair& surf_dirs) 
{
  const Point3D norm_dir = diff_p.normalize_flat();
  const float margin_angle_noise = FARUtil::MarginAngleNoise(diff_p.norm_flat(), 
                                                             FARUtil::kNearDist, 
                                                             FARUtil::kAngleNoise);
  Point3D temp_opposite_dir;
  // check first half range
  temp_opposite_dir = -surf_dirs.second;
  float in_res_thred = FARUtil::NoiseCosValue(surf_dirs.first * temp_opposite_dir, true, margin_angle_noise);
  if (norm_dir * surf_dirs.first > in_res_thred &&
      norm_dir * temp_opposite_dir > in_res_thred) {
    return true;
  }
  // check second half range
  temp_opposite_dir = -surf_dirs.first;
  in_res_thred = FARUtil::NoiseCosValue(surf_dirs.second * temp_opposite_dir, true, margin_angle_noise);
  if (norm_dir * surf_dirs.second > in_res_thred &&
      norm_dir * temp_opposite_dir > in_res_thred) {
    return true;
  }
  return false;
}

/**
 * @brief Check whether out reduced dirs holds for the supplied state.
 * @param[in] diff_p Diff p geometry in the coordinate system of the other supplied geometry values.
 * @param[in] node_ptr Node ptr exposing `free_direct`, `surf_dirs`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool FARUtil::IsOutReducedDirs(const Point3D& diff_p,
                               const NavNodePtr& node_ptr)
{
  if (node_ptr->free_direct != NodeFreeDirect::PILLAR) {
    if (!FARUtil::IsOutReducedDirs(diff_p, node_ptr->surf_dirs)) {
      return false;
    }
  }
  return true;
}

/**
 * @brief Check whether in coverage dir pairs holds for the supplied state.
 * @param[in] diff_p Diff p exposing `normalize_flat`, `norm_flat`.
 * @param[in] node_ptr Node ptr exposing `free_direct`, `surf_dirs`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool FARUtil::IsInCoverageDirPairs(const Point3D& diff_p, const NavNodePtr& node_ptr) {
  if (node_ptr->free_direct == NodeFreeDirect::PILLAR) return false;
  const Point3D norm_dir = diff_p.normalize_flat();
  const PointPair surf_dirs = node_ptr->surf_dirs;
  const float margin_angle_noise = FARUtil::MarginAngleNoise(diff_p.norm_flat(), 
                                                             FARUtil::kNearDist, 
                                                             FARUtil::kAngleNoise * 2.0f);
  const float dot_value = FARUtil::NoiseCosValue(surf_dirs.first * surf_dirs.second, true, margin_angle_noise);
  if (node_ptr->free_direct == NodeFreeDirect::CONCAVE) {
    if (norm_dir * surf_dirs.first > dot_value && norm_dir * surf_dirs.second > dot_value) {
      return true;
    }
  } else if (node_ptr->free_direct == NodeFreeDirect::CONVEX) {
    if (norm_dir * (-surf_dirs.second) > dot_value && norm_dir * (-surf_dirs.first) > dot_value) {
      return true;
    }
  }
  return false;
}

/**
 * @brief Check whether in contour dir pairs holds for the supplied state.
 * @param[in] diff_p Diff p exposing `norm_flat`.
 * @param[in] surf_dirs Surf dirs exposing `first`, `second`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool FARUtil::IsInContourDirPairs(const Point3D& diff_p,
                                 const PointPair& surf_dirs) 
{
  const float margin_angle_noise = FARUtil::MarginAngleNoise(diff_p.norm_flat(), 
                                                             FARUtil::kNearDist, 
                                                             FARUtil::kAngleNoise);
  const float margin_cos_value = cos(margin_angle_noise);
  // check first half range
  if (surf_dirs.first.norm_dot(diff_p) > margin_cos_value) {
    return true;
  }
  // check second half range
  if (surf_dirs.second.norm_dot(diff_p) > margin_cos_value) {
    return true;
  }
  return false;
}

/**
 * @brief Sum the angular differences between corresponding directions in two direction pairs.
 * @param[in] ref_dirs Ref dirs exposing `first`, `second`.
 * @param[in] compare_dirs Compare dirs exposing `first`, `second`.
 * @return The result of `a_d1 + a_d2`.
 */
float FARUtil::DirsDistance(const PointPair& ref_dirs, const PointPair& compare_dirs) {
  const float a_d1 = std::acos(ref_dirs.first.norm_dot(compare_dirs.first));
  const float a_d2 = std::acos(ref_dirs.second.norm_dot(compare_dirs.second));
  return a_d1 + a_d2;
}

/**
 * @brief Combine the paired surface directions into a normalized planar topology direction.
 * @param[in] dirs Dirs exposing `first`, `second`.
 * @param[in,out] _is_wall Whether is wall is selected for this operation.
 * @return The `Point3D` result computed from the accepted input values.
 */
Point3D FARUtil::SurfTopoDirect(const PointPair& dirs, bool& _is_wall) {
  const Point3D topo_dir = dirs.first + dirs.second;
  _is_wall = false;
  if (topo_dir.norm_flat() > FARUtil::kEpsilon) {
    return topo_dir.normalize_flat();
  } else {
    _is_wall = true;
    return Point3D(0,0,0);
  }
}

/**
 * @brief Combine the paired surface directions into a normalized planar topology direction.
 * @param[in] dirs Dirs geometry in the coordinate system of the other supplied geometry values.
 * @return The result of `FARUtil::SurfTopoDirect(dirs, UNUSE_iswall)`.
 */
Point3D FARUtil::SurfTopoDirect(const PointPair& dirs) {
  bool UNUSE_iswall;
  return FARUtil::SurfTopoDirect(dirs, UNUSE_iswall);
}

/**
 * @brief Append grid-spaced obstacle copies around each original cloud point, including optional
 *   extra Z inflation.
 * @param[in] obsCloudInOut Obs cloud in out exposing `resize`, `points`.
 * @param[in] resol Resol value in the representation given by `const float& resol`.
 * @param[in] inflate_size Inflate size value in the representation given by `const int&
 *   inflate_size`.
 * @param[in] deep_z_inflate Whether deep z inflate is selected for this operation.
 */
void FARUtil::InflateCloud(const PointCloudPtr& obsCloudInOut, 
                           const float& resol,
                           const int& inflate_size,
                           const bool& deep_z_inflate) 
{
  const std::size_t current_size = obsCloudInOut->size();
  const int z_size = deep_z_inflate ? inflate_size + 1 : inflate_size;
  const std::size_t array_size = current_size * (pow(inflate_size*2+1, 2)*(z_size*2+1) + 1);
  obsCloudInOut->resize(array_size);
  std::size_t cur_idx = current_size;
  for (std::size_t p_idx=0; p_idx<current_size; p_idx++) {
    PCLPoint p = obsCloudInOut->points[p_idx];
    for (int ix=-inflate_size; ix<=inflate_size; ix++) {
      for (int iy=-inflate_size; iy<=inflate_size; iy++) {
        for (int iz=-z_size; iz<=z_size; iz++) {
          PCLPoint ref_p;
          ref_p.x = p.x + ix * resol;
          ref_p.y = p.y + iy * resol;
          ref_p.z = p.z + iz * resol;
          ref_p.intensity = p.intensity;
          obsCloudInOut->points[cur_idx] = ref_p;
          cur_idx ++;
        }
      }
    }
  }
  obsCloudInOut->resize(cur_idx);
  FARUtil::FilterCloud(obsCloudInOut, resol);
}

/**
 * @brief Offset the angle represented by a cosine, clamp it to [0, pi], and return the resulting
 *   cosine.
 * @param[in] dot_value Dot value value in the representation given by `const float& dot_value`.
 * @param[in] is_large Whether is large is selected for this operation.
 * @param[in] noise Noise value in the representation given by `const float& noise`.
 * @return The result of `cos(margin_theta)`.
 */
float FARUtil::NoiseCosValue(const float& dot_value, const bool& is_large, const float& noise) {
  const float theta = std::acos(dot_value);
  const int sign = is_large ? 1 : -1;
  double margin_theta = theta + sign * noise;
  margin_theta = std::min(std::max(margin_theta, 0.0), M_PI);
  return cos(margin_theta);
}

/**
 * @brief Retain only cloud points whose radius-neighborhood count exceeds the configured threshold.
 * @param[in] cloudInOut Cloud in out exposing `points`.
 * @param[in] radius Radius value in the representation given by `const float& radius`.
 * @param[in] c_thred C thred value in the representation given by `const std::size_t c_thred`.
 */
void FARUtil::ClusterFilterCloud(const PointCloudPtr& cloudInOut,
                                const float& radius,
                                const std::size_t c_thred) {
  PointCloudPtr temp_ptr(new pcl::PointCloud<PCLPoint>());
  if (cloudInOut->empty()) return;
  FARUtil::kdtree_filter_cloud_->setInputCloud(cloudInOut);
  temp_ptr->clear(), temp_ptr->resize(cloudInOut->size());
  std::size_t idx = 0;
  for (const auto& p : cloudInOut->points) {
    const std::size_t counter = FARUtil::PointInXCounter(Point3D(p), radius, FARUtil::kdtree_filter_cloud_);
    if (counter > c_thred) {
      temp_ptr->points[idx] = p;
      idx ++;
    }
  }
  temp_ptr->resize(idx), *cloudInOut = *temp_ptr;
  return;
}

/**
 * @brief Translate every cloud point by the supplied Cartesian displacement.
 * @param[in] transPoint Trans point exposing `x`, `y`, `z`.
 * @param[in] cloudInOut Cloud in out geometry in the coordinate system of the other supplied
 *   geometry values.
 */
void FARUtil::TransferCloud(const Point3D& transPoint, const PointCloudPtr& cloudInOut) {
  PointCloudPtr temp_ptr(new pcl::PointCloud<PCLPoint>());
  pcl::copyPointCloud(*cloudInOut, *temp_ptr);
  Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
  transform(0,3) = transPoint.x;
  transform(1,3) = transPoint.y;
  transform(2,3) = transPoint.z;
  pcl::transformPointCloud(*temp_ptr, *cloudInOut, transform);
}

/**
 * @brief Extract overlap cloud.
 * @param[in] cloudIn Cloud in geometry in the coordinate system of the other supplied geometry
 *   values.
 * @param[in] cloudRef Cloud ref geometry in the coordinate system of the other supplied geometry
 *   values.
 * @param[in] cloudOverlapOut Cloud overlap out exposing `resize`, `points`.
 * @param[in] margin_ratio Margin ratio value in the representation given by `const float&
 *   margin_ratio`.
 */
void FARUtil::ExtractOverlapCloud(const PointCloudPtr& cloudIn,
                                 const PointCloudPtr& cloudRef,
                                 const PointCloudPtr& cloudOverlapOut,
                                 const float& margin_ratio)
{
  PointCloudPtr temp_cloud(new pcl::PointCloud<PCLPoint>());
  FARUtil::ResetCloudIntensity(cloudIn, true);
  FARUtil::ResetCloudIntensity(cloudRef, false);
  *temp_cloud = *cloudIn + *cloudRef;
  const float leaf_size = margin_ratio * FARUtil::kLeafSize;;
  FARUtil::FilterCloud(temp_cloud, leaf_size);
  cloudOverlapOut->clear(), cloudOverlapOut->resize(temp_cloud->size());
  std::size_t idx = 0;
  for (const auto& p : temp_cloud->points) {
    if (p.intensity > 0.0 && p.intensity < 255.0) {
      cloudOverlapOut->points[idx] = p;
      idx ++;
    }
  }
  cloudOverlapOut->resize(idx);
}

/**
 * @brief Remove overlap cloud.
 * @param[in] cloudInOut Cloud in out exposing `resize`, `points`.
 * @param[in] cloudRef Cloud ref geometry in the coordinate system of the other supplied geometry
 *   values.
 * @param[in] is_copy_cloud Whether is copy cloud is selected for this operation.
 */
void FARUtil::RemoveOverlapCloud(const PointCloudPtr& cloudInOut,
                                 const PointCloudPtr& cloudRef,
                                 const bool& is_copy_cloud) 
{
  if (cloudRef->empty() || cloudInOut->empty()) return;
  PointCloudPtr temp_cloud(new pcl::PointCloud<PCLPoint>());
  PointCloudPtr ref_cloud = cloudRef;
  if (is_copy_cloud) {
    PointCloudPtr copyRefCloud(new pcl::PointCloud<PCLPoint>());
    pcl::copyPointCloud(*cloudRef, *copyRefCloud);
    ref_cloud = copyRefCloud;
  }
  FARUtil::ResetCloudIntensity(cloudInOut, true);
  FARUtil::ResetCloudIntensity(ref_cloud, false);
  *temp_cloud = *cloudInOut + *ref_cloud;
  const float leaf_size = FARUtil::kLeafSize * 1.2;
  FARUtil::FilterCloud(temp_cloud, leaf_size);
  cloudInOut->clear(), cloudInOut->resize(temp_cloud->size());
  std::size_t idx = 0;
  for (const auto& p : temp_cloud->points) {
    if (p.intensity < 255.0) continue;
    cloudInOut->points[idx] = p;
    idx++;
  }
  cloudInOut->resize(idx);
}

/**
 * @brief Append time-tagged points and remove stacked points older than the ROS-time retention
 *   duration.
 * @param[in] curInCloud Cur in cloud geometry in the coordinate system of the other supplied
 *   geometry values.
 * @param[in] StackCloud Stack cloud exposing `points`.
 * @param[in] duration Duration value in the representation given by `const float& duration`.
 * @param[in] nh ROS node handle used to create the component interfaces and load its parameters.
 */
void FARUtil::StackCloudByTime(const PointCloudPtr& curInCloud,
                              const PointCloudPtr& StackCloud,
                              const float& duration,
                              const rclcpp::Node::SharedPtr nh) 
{
  pcl::PointIndices::Ptr outliers(new pcl::PointIndices());
  outliers->indices.resize(StackCloud->size());
  FARUtil::ResetCloudIntensityWithTime(curInCloud, nh);
  *StackCloud += *curInCloud;
  std::size_t idx = 0;
  std::size_t outIdx = 0;
  const float curTime = nh->now().seconds() - FARUtil::systemStartTime;
  for (const auto& pcl_p : StackCloud->points) {
    if (curTime - pcl_p.intensity > duration) {
      outliers->indices[outIdx] = idx;
      outIdx ++;
    }
    idx ++;
  }
  outliers->indices.resize(outIdx);
  FARUtil::RemoveIndicesFromCloud(outliers, StackCloud);
}

/**
 * @brief Remove indices from cloud.
 * @param[in] outliers Outliers geometry in the coordinate system of the other supplied geometry
 *   values.
 * @param[in] cloudInOut Cloud in out geometry in the coordinate system of the other supplied
 *   geometry values.
 */
void FARUtil::RemoveIndicesFromCloud(const pcl::PointIndices::Ptr& outliers,
                                    const PointCloudPtr& cloudInOut) {
  pcl::ExtractIndices<PCLPoint> extract;
  extract.setInputCloud(cloudInOut);
  extract.setIndices(outliers);
  extract.setNegative(true);
  extract.filter(*cloudInOut);
}

/**
 * @brief Approximate atan2(y, x) in radians with quadrant correction.
 * @param[in] y Y value in the representation given by `const float& y`.
 * @param[in] x X value in the representation given by `const float x`.
 * @return Current `th` value.
 */
float FARUtil::ApproxAtan2(const float& y, const float x) {
  const float ay = std::abs(y);
  const float ax = std::abs(x);
  const float n1 = 0.97239411f;
  const float n2 = -0.19194795f;
  const float z = ay > ax ? ax / ay : ay / ax;  // [0,1]
  float th = (n1 + n2 * z * z) * z;
  if (ay > ax)
    th = M_PI_2 - th;  // [0,π/2]
  if (x < 0)
    th = M_PI - th;      // [0,π]
  th = copysign(th, y);  // [-π,π]
  return th;
}

/**
 * @brief Compute Euclidean distance between two image-plane points in pixels.
 * @param[in] pre_p Pre p exposing `x`, `y`.
 * @param[in] cur_p Cur p exposing `x`, `y`.
 * @return The result of `std::hypotf(pre_p.x - cur_p.x, pre_p.y - cur_p.y)`.
 */
float FARUtil::PixelDistance(const cv::Point2f& pre_p, const cv::Point2f& cur_p) {
  return std::hypotf(pre_p.x - cur_p.x, pre_p.y - cur_p.y);
}

/**
 * @brief Measure the planar perpendicular distance to the supplied line segment.
 * @param[in] start_p Start p geometry in the coordinate system of the other supplied geometry
 *   values.
 * @param[in] end_p End p geometry in the coordinate system of the other supplied geometry values.
 * @param[in] cur_p Cur p geometry in the coordinate system of the other supplied geometry values.
 * @return The result of `sin(acos(dot_value)) * diff_p.norm_flat()`.
 */
float FARUtil::VerticalDistToLine2D(const Point3D& start_p, 
                                  const Point3D& end_p, 
                                  const Point3D& cur_p) 
{
  const Point3D line_dir = end_p - start_p;
  const Point3D diff_p   = cur_p - start_p;
  const float dot_value  = line_dir.norm_flat_dot(diff_p);
  return sin(acos(dot_value)) * diff_p.norm_flat();
}

/**
 * @brief Estimate the contour surface direction from neighboring contour endpoints.
 * @param[in] end_p End p geometry in the coordinate system of the other supplied geometry values.
 * @param[in] start_p Start p geometry in the coordinate system of the other supplied geometry
 *   values.
 * @param[in] center_p Center p geometry in the coordinate system of the other supplied geometry
 *   values.
 * @param[in] radius Radius value in the representation given by `const float& radius`.
 * @return The `Point3D` result computed from the accepted input values.
 */
Point3D FARUtil::ContourSurfDirs(const Point3D& end_p, 
                                 const Point3D& start_p, 
                                 const Point3D& center_p,
                                 const float& radius) 
{
  const float D = (center_p - end_p).norm_flat();
  const float phi = std::acos((center_p - end_p).norm_flat_dot(start_p - end_p));
  const float H = D * sin(phi);
  if (H < FARUtil::kEpsilon) { // co-linear
    return (end_p - center_p).normalize_flat();
  }
  const float theta = asin(FARUtil::ClampAbsRange(H / radius, 1.0f));
  const Point3D dir = (start_p - end_p).normalize_flat();
  const Point3D V_p = end_p + dir * D * cos(phi);
  const Point3D K_p = V_p - dir * radius * cos(theta);
  return (K_p - center_p).normalize_flat();;
}

/**
 * @brief Compute the normalized dot product of two rays from the shared vertex.
 * @param[in] vertex Vertex geometry in the coordinate system of the other supplied geometry values.
 * @param[in] p1 P1 geometry in the coordinate system of the other supplied geometry values.
 * @param[in] p2 P2 geometry in the coordinate system of the other supplied geometry values.
 * @return The result of `dir1.norm_dot(dir2)`.
 */
float FARUtil::CosinTheta(const Point3D& vertex, const Point3D& p1, const Point3D& p2) {
  const Point3D dir1 = p1 - vertex;
  const Point3D dir2 = p2 - vertex;
  return dir1.norm_dot(dir2);
}

/**
 * @brief Align the ordering of paired directions with the supplied reference pair.
 * @param[in] ref_dir Ref dir exposing `first`, `second`.
 * @param[in,out] dirInOUt Dir in o ut exposing `first`, `second`.
 */
void FARUtil::CorrectDirectOrder(const PointPair& ref_dir, PointPair& dirInOUt) {
  PointPair temp_dir = dirInOUt;
  if (ref_dir.first * dirInOUt.first  + ref_dir.second * dirInOUt.second < 
      ref_dir.first * dirInOUt.second + ref_dir.second * dirInOUt.first) 
  {
      dirInOUt.first = temp_dir.second;
      dirInOUt.second = temp_dir.first;
  }
} 

/**
 * @brief Count direction pairs equal to the downward pillar sentinel.
 * @param[in] dirs_stack Dirs stack geometry in the coordinate system of the other supplied geometry
 *   values.
 * @return Current `counter` value.
 */
std::size_t FARUtil::CounterOfPillar(const std::deque<PointPair>& dirs_stack) {
  std::size_t counter = 0;
  const PointPair pillar_dir = PointPair(Point3D(0,0,-1), Point3D(0,0,-1));
  for (const auto& p_pair : dirs_stack) {
    if (p_pair == pillar_dir) {
      counter ++;
    }
  }
  return counter;
}

/**
 * @brief Estimate a consensus Cartesian position and count its supporting samples.
 * @param[in] pos_filter_stack Pos filter stack geometry in the coordinate system of the other
 *   supplied geometry values.
 * @param[in] margin Margin value in the representation given by `const float& margin`.
 * @param[in,out] inlier_size Inlier size value in the representation given by `std::size_t&
 *   inlier_size`.
 * @return The result of `FARUtil::AveragePoints(inlier_stack)`.
 */
Point3D FARUtil::RANSACPoisiton(const std::deque<Point3D>& pos_filter_stack, const float& margin, std::size_t& inlier_size) {
  inlier_size = 0;
  PointStack inlier_stack;
  for (const auto& p : pos_filter_stack) {
    std::size_t temp_inlier_size = 0;
    PointStack temp_inlier_stack;
    temp_inlier_stack.clear();
    for (const auto& cp : pos_filter_stack) {
      if ((p - cp).norm_flat() < margin) {
        temp_inlier_stack.push_back(cp);
        temp_inlier_size ++;
      }
    }
    if (temp_inlier_size > inlier_size) {
      inlier_stack = temp_inlier_stack;
      inlier_size = temp_inlier_size;
    }
  }
  return FARUtil::AveragePoints(inlier_stack);
}

/**
 * @brief Estimate consensus surface directions and count their supporting samples.
 * @param[in] surf_dirs_stack Surf dirs stack geometry in the coordinate system of the other
 *   supplied geometry values.
 * @param[in] margin Margin value in the representation given by `const float& margin`.
 * @param[in,out] inlier_size Inlier size value in the representation given by `std::size_t&
 *   inlier_size`.
 * @return The `PointPair` result computed from the accepted input values.
 */
PointPair FARUtil::RANSACSurfDirs(const std::deque<PointPair>& surf_dirs_stack, const float& margin, std::size_t& inlier_size) {
  inlier_size = 0;
  std::vector<PointPair> inlier_stack;
  const std::size_t pillar_size = FARUtil::CounterOfPillar(surf_dirs_stack);
  const PointPair pillar_dir = PointPair(Point3D(0,0,-1), Point3D(0,0,-1));
  for (const auto& dir_pair : surf_dirs_stack) {
    if (dir_pair == pillar_dir) continue;
    std::size_t temp_inlier_size = 0;
    std::vector<PointPair> temp_inlier_stack;
    temp_inlier_stack.clear();
    for (const auto& cdir_pair : surf_dirs_stack) {
      if (cdir_pair == pillar_dir) continue;
      if (FARUtil::DirsDistance(dir_pair, cdir_pair) < margin) {
        temp_inlier_stack.push_back(cdir_pair);
        temp_inlier_size ++;
      }
    }
    if (temp_inlier_size > inlier_size) {
      inlier_stack = temp_inlier_stack;
      inlier_size = temp_inlier_size;
    }
  }
  if (pillar_size > inlier_size) { // this node should be a pillar
    inlier_size = pillar_size;
    return pillar_dir;
  }
  return FARUtil::AverageDirs(inlier_stack);
}

/**
 * @brief Normalize accumulated direction pairs while excluding the pillar sentinel.
 * @param[in] dirs_stack Dirs stack geometry in the coordinate system of the other supplied geometry
 *   values.
 * @return The result of `PointPair(mean_dir1, mean_dir2)`.
 */
PointPair FARUtil::AverageDirs(const std::vector<PointPair>& dirs_stack) {
  const PointPair pillar_dir = PointPair(Point3D(0,0,-1), Point3D(0,0,-1));
  Point3D mean_dir1(0,0,0);
  Point3D mean_dir2(0,0,0);
  for (const auto& dir_pair : dirs_stack) {
    if (dir_pair == pillar_dir) continue;
    mean_dir1 = mean_dir1 + dir_pair.first;
    mean_dir2 = mean_dir2 + dir_pair.second; 
  }
  mean_dir1 = mean_dir1.normalize();
  mean_dir2 = mean_dir2.normalize();
  return PointPair(mean_dir1, mean_dir2);
}

/**
 * @brief Convert ct node stack to pcl.
 * @param[in] ctnode_stack Graph node used as ctnode stack in the connectivity or route calculation.
 * @param[in] point_cloud_ptr Point cloud ptr exposing `resize`, `points`.
 */
void FARUtil::ConvertCTNodeStackToPCL(const CTNodeStack& ctnode_stack, 
                                     const PointCloudPtr& point_cloud_ptr)
{
  const std::size_t N = ctnode_stack.size();
  point_cloud_ptr->clear(), point_cloud_ptr->resize(N);
  for (std::size_t i=0; i<N; i++) {
    point_cloud_ptr->points[i] = FARUtil::Point3DToPCLPoint(ctnode_stack[i]->position);
  }
}

/**
 * @brief Crop box cloud.
 * @param[in] cloudInOut Cloud in out geometry in the coordinate system of the other supplied
 *   geometry values.
 * @param[in] center_p Center p exposing `x`, `y`, `z`.
 * @param[in] crop_size Crop size exposing `x`, `y`, `z`.
 */
void FARUtil::CropBoxCloud(const PointCloudPtr& cloudInOut, 
                          const Point3D& center_p, 
                          const Point3D& crop_size) 
{
  pcl::CropBox<PCLPoint> boxFilter;
  pcl::PointCloud<PCLPoint> cropBox_cloud;
  Eigen::Vector4f min_vec(center_p.x - crop_size.x,
                          center_p.y - crop_size.y,
                          center_p.z - crop_size.z, 1.0f);
  Eigen::Vector4f max_vec(center_p.x + crop_size.x,
                          center_p.y + crop_size.y,
                          center_p.z + crop_size.z, 1.0f);
  boxFilter.setMin(min_vec), boxFilter.setMax(max_vec);
  boxFilter.setInputCloud(cloudInOut);
  boxFilter.filter(cropBox_cloud);
  *cloudInOut = cropBox_cloud;
}

/**
 * @brief Check whether in cylinder holds for the supplied state.
 * @param[in] from_p From p geometry in the coordinate system of the other supplied geometry values.
 * @param[in] end_p End p geometry in the coordinate system of the other supplied geometry values.
 * @param[in] cur_p Cur p geometry in the coordinate system of the other supplied geometry values.
 * @param[in] radius Radius value in the representation given by `const float& radius`.
 * @param[in] is_2D Whether is 2 d is selected for this operation.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool FARUtil::IsInCylinder(const Point3D& from_p, const Point3D& end_p, const Point3D& cur_p, const float& radius, const bool& is_2D) {
  const Point3D unit_axial = is_2D ? (end_p - from_p).normalize_flat() : (end_p - from_p).normalize();
  const Point3D vec = cur_p - from_p;
  const float proj_scalar = vec * unit_axial;
  float temp_line_dist = is_2D ? (end_p - from_p).norm_flat() : (end_p - from_p).norm();
  if (proj_scalar < - radius || proj_scalar > temp_line_dist + radius) {
      return false;
  }
  const Point3D vec_axial = unit_axial * proj_scalar;
  temp_line_dist = is_2D ? (vec - vec_axial).norm_flat() : (vec - vec_axial).norm();
  if (temp_line_dist > radius) {
      return false;
  }
  return true;
}

/**
 * @brief Create points around center.
 * @param[in] center_p Center p exposing `x`, `y`, `z`.
 * @param[in] radius Radius value in the representation given by `const float& radius`.
 * @param[in] resol Resol value in the representation given by `const float& resol`.
 * @param[in,out] points_stack Points stack exposing `resize`.
 * @param[in] is_sort Whether is sort is selected for this operation.
 */
void FARUtil::CreatePointsAroundCenter(const Point3D& center_p, 
                                      const float& radius,
                                      const float& resol,
                                      PointStack& points_stack,
                                      const bool& is_sort)
{
  const int H_SIZE = std::ceil(radius / resol);
  const std::size_t grid_size = (2*H_SIZE+1) * (2*H_SIZE+1);
  points_stack.clear(), points_stack.resize(grid_size);
  std::size_t idx = 0;
  for (int i=-H_SIZE; i<=H_SIZE; i++) {
      for (int j=-H_SIZE; j<=H_SIZE; j++) {
          Point3D p(center_p.x+resol*i, center_p.y+resol*j, center_p.z);
          p.intensity = (p - center_p).norm();
          points_stack[idx] = p;
          idx ++;
      }
  }
  points_stack.resize(idx);
  if (is_sort) {
    std::sort(points_stack.begin(), points_stack.end(), intensity_comp());
  }
}

/**
 * @brief Check whether vote true holds for the supplied state.
 * @param[in] votes Votes value in the representation given by `const std::deque<int>& votes`.
 * @param[in] is_balance Whether is balance is selected for this operation.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool FARUtil::IsVoteTrue(const std::deque<int>& votes, const bool& is_balance) {
  const int N = votes.size();
  const float sum = std::accumulate(votes.begin(), votes.end(), 0);
  const float factor = is_balance ? 2.0f : 3.0f;
  if (sum > std::floor(N / factor)) {
      return true;
  }
  return false;
}

/**
 * @brief Find the insertion rank of a count in a descending vote-count sequence.
 * @param[in] c C value checked against `ordered_votes`.
 * @param[in] ordered_votes Ordered votes elements in the ordering required by the declared
 *   container type.
 * @return Current `idx` value.
 */
int FARUtil::VoteRankInVotes(const int& c, const std::vector<int>& ordered_votes) {
  int idx = 0;
  while (idx < int(ordered_votes.size()) && c < ordered_votes[idx]) {
      idx ++;
  }
  return idx;
}

/**
 * @brief Check whether out reach node holds for the supplied state.
 * @param[in] node_ptr Node ptr exposing `connect_nodes`, `contour_connects`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool FARUtil::IsOutReachNode(const NavNodePtr& node_ptr) {
  // check whether or not this node is connect to a node beyond planning range
  for (const auto& cnode : node_ptr->connect_nodes) {
      if (!cnode->is_near_nodes && !FARUtil::IsOutsideGoal(cnode) &&
          !FARUtil::IsTypeInStack(cnode, node_ptr->contour_connects)) 
      {
          return true;
      }
  }
  return false;
}

/**
 * @brief Check whether point in local range holds for the supplied state.
 * @param[in] p P geometry in the coordinate system of the other supplied geometry values.
 * @param[in] is_large_h Whether is large h is selected for this operation.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool FARUtil::IsPointInLocalRange(const Point3D& p, const bool& is_large_h) {
  const float H = is_large_h ? FARUtil::kTolerZ + FARUtil::kHeightVoxel : FARUtil::kTolerZ;
  if (FARUtil::IsPointInToleratedHeight(p, H) && (p - FARUtil::odom_pos).norm() < FARUtil::kSensorRange) {
      return true;
  }
  return false;
}

/**
 * @brief Check whether point in margin range holds for the supplied state.
 * @param[in] p P geometry in the coordinate system of the other supplied geometry values.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool FARUtil::IsPointInMarginRange(const Point3D& p) {
  if (FARUtil::IsPointInToleratedHeight(p, FARUtil::kMarginHeight) && (p - FARUtil::odom_pos).norm() < FARUtil::kMarginDist) {
      return true;
  }
  return false;
}

/**
 * @brief Compute XY distance to the nearest point of a finite line segment.
 * @param[in] p P exposing `x`, `y`.
 * @param[in] line Line exposing `first`, `second`.
 * @return The result of `sqrt(dx * dx + dy * dy)`.
 */
float FARUtil::DistanceToLineSeg2D(const Point3D& p, const PointPair& line) {
  /* Source: https://stackoverflow.com/questions/849211/shortest-distance-between-a-point-and-a-line-segment */
  float A, B, C, D, dot, len_sq, param, xx, yy, dx, dy;
  A = (p - line.first).x, B = (p - line.first).y;
  C = (line.second - line.first).x, D = (line.second - line.first).y;
  dot = A * C + B * D;
  len_sq = C * C + D * D;
  param = -1.0f;
  if (len_sq != 0.0f) param = dot / len_sq;
  if (param < 0.0f) {
    xx = line.first.x, yy = line.first.y;
  } else if (param > 1.0f) {
    xx = line.second.x, yy = line.second.y;
  } else {
    xx = line.first.x + param * C;
    yy = line.first.y + param * D;
  }
  dx = p.x - xx, dy = p.y - yy;
  return sqrt(dx * dx + dy * dy);
}

/**
 * @brief Compare XY vectors by clockwise angle, breaking collinear ties by their squared distance.
 * @param[in] a A exposing `x`, `y`.
 * @param[in] b B exposing `x`, `y`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool FARUtil::ClockwiseLess(const Point3D& a, const Point3D& b) {
  /* Source: https://stackoverflow.com/questions/6989100/sort-points-in-clockwise-order */
  if (a.x >= 0.0f && b.x < 0.0f)
        return true;
    if (a.x < 0.0f && b.x >= 0.0f)
        return false;
    if (a.x == 0.0f && b.x == 0.0f) {
        if (a.y >= 0.0f || b.y >= 0.0f) return a.y > b.y;
        return b.y > a.y;
    }
    // compute the cross product of vectors (center -> a) x (center -> b)
    float det = (a.x ) * (b.y) - (b.x ) * (a.y);
    if (det < 0.0f)
        return true;
    if (det > 0.0f)
        return false;
    // points a and b are on the same line from the center
    // check which point is closer to the center
    float d1 = (a.x) * (a.x) + (a.y) * (a.y);
    float d2 = (b.x) * (b.x) + (b.y) * (b.y);
    return d1 > d2;
}

/**
 * @brief Order the endpoints of an edge clockwise relative to the supplied center.
 * @param[in] center Center geometry in the coordinate system of the other supplied geometry values.
 * @param[in,out] edge Edge exposing `first`, `second`.
 */
void FARUtil::ClockwiseTwoPoints(const Point3D& center, PointPair& edge) {
  PointPair edge_copy;
  edge_copy.first = Point3D(edge.first), edge_copy.second = Point3D(edge.second);
  Point3D center_copy = Point3D(center);
  const Point3D c = (center + edge.first + edge.second) / 3.0f;
  PointStack vertices;
  edge_copy.first = edge_copy.first - c; vertices.push_back(edge_copy.first);
  edge_copy.second = edge_copy.second - c; vertices.push_back(edge_copy.second);
  center_copy = center_copy - c; vertices.push_back(center_copy);
  std::sort(vertices.begin(), vertices.end(), ClockwiseLess);
  int center_id = 0;
  for (int i=0; i<3; i++) {
    if (FARUtil::IsSamePoint3D(vertices[i], center_copy)) {
      center_id = i;
      break;
    }
  }
  edge.first = vertices[FARUtil::Mod(center_id+1, 3)] + c;
  edge.second = vertices[FARUtil::Mod(center_id+2, 3)] + c;
}

struct {
  /**
   * @brief Evaluate the comparison or hash functor for the supplied values.
   * @param[in] edge1 Edge1 exposing `first`, `second`.
   * @param[in] edge2 Edge2 exposing `first`, `second`.
   * @return The result of `FARUtil::ClockwiseLess(center1, center2)`.
   */
  bool operator() (const PointPair& edge1, const PointPair& edge2) const {
    const Point3D center1 = (edge1.first + edge1.second) / 2.0f;
    const Point3D center2 = (edge2.first + edge2.second) / 2.0f;
    return FARUtil::ClockwiseLess(center1, center2); 
  }
} EdgeClockwiseLess;

/**
 * @brief Order edges around the supplied center and orient each endpoint pair clockwise.
 * @param[in] center Center geometry in the coordinate system of the other supplied geometry values.
 * @param edges Edges geometry in the coordinate system of the other supplied geometry values.
 */
void FARUtil::SortEdgesClockWise(const Point3D& center, std::vector<PointPair>& edges) {
  for (auto& edge : edges) {
    edge.first  = edge.first - center;
    edge.second = edge.second - center; 
  }
  std::sort(edges.begin(), edges.end(), EdgeClockwiseLess);
  for (auto& edge : edges) {
    edge.first  = edge.first + center;
    edge.second = edge.second + center; 
  }
  for (auto& edge : edges) {
    FARUtil::ClockwiseTwoPoints(center, edge);
  }
}

/**
 * @brief Measure overlap between the supplied planar line segments.
 * @param[in] line1 Line1 exposing `first`, `second`.
 * @param[in] line2 Line2 exposing `first`, `second`.
 * @return The `float` result computed from the accepted input values.
 */
float FARUtil::LineMatchPercentage(const PointPair& line1, const PointPair& line2) {
  const float ds = (line1.first - line2.first).norm_flat();
  const float theta = acos((line1.second - line1.first).norm_flat_dot(line2.second - line2.first));
  if (theta > FARUtil::kAcceptAlign || ds > FARUtil::kNavClearDist) return 0.0f;
  const float contour_ds = (line2.second - line2.first).norm_flat();
  float match_ds = contour_ds;
  if (theta > FARUtil::kEpsilon) {
    match_ds = std::min(match_ds, FARUtil::kNavClearDist / tan(theta));
  }
  return match_ds / contour_ds;
}
