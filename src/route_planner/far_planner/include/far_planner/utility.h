/**
 * @file utility.h
 * @brief Utility interfaces, state and value helpers.
 */
#ifndef FAR_UTILITY_H
#define FAR_UTILITY_H

/* C++ Library */
#include <memory>
#include <string>
#include <time.h>
#include <queue>
#include <algorithm>
#include <unordered_set>
#include <boost/functional/hash.hpp>

/*Internal Library*/
#include "point_struct.h"
#include "node_struct.h"
#include "grid.h"

/*ROS2 Library*/
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float32.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>

// Need to convert visibility_graph_msg
#include <visibility_graph_msg/msg/graph.hpp>
#include <visibility_graph_msg/msg/node.hpp>

/*OpenCV Library*/
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>

/* PCL Library*/
#include <pcl/pcl_macros.h>
#include <pcl/point_cloud.h>
#include <pcl/search/kdtree.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/filters/extract_indices.h>

/* PCL + ROS2 Library*/
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

/* Utility Header Timer */
#include "time_measure.h"

typedef pcl::KdTreeFLANN<PCLPoint>::Ptr PointKdTreePtr;
typedef std::vector<Point3D> PointStack;
typedef std::vector<cv::Point2f> CVPointStack;
typedef std::vector<NavNodePtr> NodePtrStack;

typedef std::vector<std::size_t> IdxStack;
typedef std::unordered_set<std::size_t> IdxSet;
typedef std::unordered_map<std::size_t, std::size_t> IdxMap;

/**
 * @brief Angle noise direct states and diagnostic values.
 */
enum AngleNoiseDirect {
    NARROW = 1,
    WIDE =  -1,
    NO_NOISE = 0
};

/**
 * @brief Far util state and value representation used by this component.
 */
class FARUtil {
public:
    FARUtil() = default;
    ~FARUtil() = default;
    /* Static Constant Values*/ 
    static const float  kEpsilon;
    static const float  kINF;
    static bool  IsStaticEnv;
    static bool  IsDebug;
    static bool  IsMultiLayer;
    static Point3D robot_pos;
    static Point3D odom_pos;
    static Point3D map_origin;
    static Point3D free_odom_p; 
    static float robot_dim;
    static float kAngleNoise;
    static float kCellLength;
    static float kCellHeight;
    static float vehicle_height;
    static float kLeafSize;
    static float kHeightVoxel;
    static float kNavClearDist;
    static float kNearDist;
    static float kMatchDist;
    static float kProjectDist;
    static float kNewPIThred;
    static float kSensorRange;
    static float kMarginDist;
    static float kLocalPlanRange;
    static float kMarginHeight;
    static float kTerrainRange;
    static float kFreeZ;
    static float kObsDecayTime;
    static float kNewDecayTime;
    static int   kDyObsThred;
    static int   KNewPointC;
    static int   kObsInflate;
    static float kTolerZ;
    static float kAcceptAlign;
    static float kVizRatio;
    static double systemStartTime;
    static TimeMeasure Timer;
    static std::string worldFrameId;
    // PCL Clouds
    static PointCloudPtr surround_obs_cloud_;   // surround obstacle cloud
    static PointCloudPtr surround_free_cloud_;  // surround free space cloud
    static PointCloudPtr stack_new_cloud_;      // new obstacle points cloud      
    static PointCloudPtr stack_dyobs_cloud_;
    static PointCloudPtr cur_new_cloud_;
    static PointCloudPtr cur_dyobs_cloud_;
    static PointCloudPtr cur_scan_cloud_;
    static PointCloudPtr local_terrain_obs_;
    static PointCloudPtr local_terrain_free_;
    // kdTree cloud
    static PointKdTreePtr kdtree_new_cloud_;
    static PointKdTreePtr kdtree_filter_cloud_;

    /*
    Input: New sensor input cloud and Cached surround cloud
    Output: Update new_cloud_
    */
    /**
     * @brief /* Input: New sensor input cloud and Cached surround cloud Output: Update new_cloud_.
     * @param[in] cloudIn Cloud in geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] cloudRefer Cloud refer geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in] cloudNew Cloud new exposing `points`.
     */
    static void ExtractNewObsPointCloud(const PointCloudPtr& cloudIn,
                                        const PointCloudPtr& cloudRefer,
                                        const PointCloudPtr& cloudNew);

    /**
     * @brief Reset cloud intensity.
     * @param[in] cloudIn Cloud in exposing `points`.
     * @param[in] isHigh Whether is high is selected for this operation.
     */
    static void ResetCloudIntensity(const PointCloudPtr& cloudIn, const bool isHigh);

    /**
     * @brief Reset cloud intensity with time.
     * @param[in] cloudInOut Cloud in out exposing `points`.
     * @param[in] nh ROS node handle used to create the component interfaces and load its
     *   parameters.
     */
    static void ResetCloudIntensityWithTime(const PointCloudPtr& cloudInOut, const rclcpp::Node::SharedPtr nh);

    /**
     * @brief Crop pcl cloud.
     * @param[in] cloudIn Cloud in exposing `points`.
     * @param[in] cloudCropped Cloud cropped exposing `resize`, `points`.
     * @param[in] centriod Centriod geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] range Range value in the representation given by `const float& range`.
     */
    static void CropPCLCloud(const PointCloudPtr& cloudIn,
                             const PointCloudPtr& cloudCropped,
                             const Point3D& centriod,
                             const float& range);

    /**
     * @brief Crop pcl cloud.
     * @param[in] cloudInOut Cloud in out geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in] centriod Centriod geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] range Range value in the representation given by `const float& range`.
     */
    static void CropPCLCloud(const PointCloudPtr& cloudInOut,
                             const Point3D& centriod,
                             const float& range);

    /**
     * @brief Crop box cloud.
     * @param[in] cloudInOut Cloud in out geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in] center_p Center p exposing `x`, `y`, `z`.
     * @param[in] crop_size Crop size exposing `x`, `y`, `z`.
     */
    static void CropBoxCloud(const PointCloudPtr& cloudInOut, const Point3D& center_p, const Point3D& crop_size);

    /**
     * @brief Retain only cloud points whose radius-neighborhood count exceeds the configured
     *   threshold.
     * @param[in] cloudInOut Cloud in out exposing `points`.
     * @param[in] radius Radius value in the representation given by `const float& radius`.
     * @param[in] c_thred C thred value in the representation given by `const std::size_t c_thred`.
     */
    static void ClusterFilterCloud(const PointCloudPtr& cloudInOut, 
                                   const float& radius,
                                   const std::size_t c_thred);

    /**
     * @brief Crop cloud within height.
     * @param[in] cloudInOut Cloud in out exposing `points`.
     * @param[in] height Physical height used by the supplied geometry; units follow the surrounding
     *   coordinate values.
     */
    static void CropCloudWithinHeight(const PointCloudPtr& cloudInOut, const float& height);

    /**
     * @brief Append time-tagged points and remove stacked points older than the ROS-time retention
     *   duration.
     * @param[in] curInCloud Cur in cloud geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in] StackCloud Stack cloud exposing `points`.
     * @param[in] duration Duration value in the representation given by `const float& duration`.
     * @param[in] nh ROS node handle used to create the component interfaces and load its
     *   parameters.
     */
    static void StackCloudByTime(const PointCloudPtr& curInCloud,
                                 const PointCloudPtr& StackCloud,
                                 const float& duration,
                                 const rclcpp::Node::SharedPtr nh);

    /**
     * @brief Translate every cloud point by the supplied Cartesian displacement.
     * @param[in] transPoint Trans point exposing `x`, `y`, `z`.
     * @param[in] cloudInOut Cloud in out geometry in the coordinate system of the other supplied
     *   geometry values.
     */
    static void TransferCloud(const Point3D& transPoint,
                              const PointCloudPtr& cloudInOut);

    /**
     * @brief Convert cloud to pcl.
     * @param[in] point_stack Point stack geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in] point_cloud_ptr Point cloud ptr exposing `points`.
     */
    static void ConvertCloudToPCL(const PointStack& point_stack, 
                                  const PointCloudPtr& point_cloud_ptr); 

    /**
     * @brief Convert ct node stack to pcl.
     * @param[in] ctnode_stack Graph node used as ctnode stack in the connectivity or route
     *   calculation.
     * @param[in] point_cloud_ptr Point cloud ptr exposing `resize`, `points`.
     */
    static void ConvertCTNodeStackToPCL(const CTNodeStack& ctnode_stack, 
                                        const PointCloudPtr& point_cloud_ptr);

    /**
     * @brief Filter cloud.
     * @param[in] point_cloud Point cloud geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in] leaf_size Leaf size value in the representation given by `const float& leaf_size`.
     */
    static void FilterCloud(const PointCloudPtr& point_cloud, const float& leaf_size);

    /**
     * @brief Filter cloud.
     * @param[in] point_cloud Point cloud geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in] leaf_size Leaf size geometry in the coordinate system of the other supplied
     *   geometry values.
     */
    static void FilterCloud(const PointCloudPtr& point_cloud, const Eigen::Vector3d& leaf_size);

    /**
     * @brief Transform a nonempty cloud in place using the latest available transform between the
     *   named frames.
     * @param[in] from_frame_id From frame id text used by this operation.
     * @param[in] to_frame_id To frame id text used by this operation.
     * @param[in] tf_buffer Tf buffer exposing `lookupTransform`.
     * @param[in] cloudInOut Cloud in out geometry in the coordinate system of the other supplied
     *   geometry values.
     */
    static void TransformPCLFrame(const std::string& from_frame_id,
                                  const std::string& to_frame_id,
                                  const std::shared_ptr<tf2_ros::Buffer>& tf_buffer,
                                  const PointCloudPtr& cloudInOut);

    /**
     * @brief Transform one Cartesian point in place, retaining its input coordinates if TF lookup
     *   fails.
     * @param[in] from_frame_id From frame id text used by this operation.
     * @param[in] to_frame_id To frame id text used by this operation.
     * @param[in] tf_buffer Tf buffer exposing `transform`.
     * @param[in,out] point Point exposing `x`, `y`, `z`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool TransformPoint3DFrame(const std::string& from_frame_id,
                                      const std::string& to_frame_id,
                                      const std::shared_ptr<tf2_ros::Buffer>& tf_buffer,
                                      Point3D& point);

    /**
     * @brief Check whether same frame id holds for the supplied state.
     * @param[in] cur_frame Cur frame exposing `substr`.
     * @param[in] ref_frame Ref frame exposing `substr`.
     * @return The result of `str1 == str2`.
     */
    static bool IsSameFrameID(const std::string& cur_frame, const std::string& ref_frame);

    /**
     * @brief Remove nan inf points.
     * @param[in] cloudInOut Cloud in out exposing `points`.
     */
    static void RemoveNanInfPoints(const PointCloudPtr& cloudInOut);

    /**
     * @brief Check whether point near new points holds for the supplied state.
     * @param[in] p P geometry in the coordinate system of the other supplied geometry values.
     * @param[in] is_creation Whether is creation is selected for this operation.
     * @return The result of `(near_c > counter_limit) ? true : false`.
     */
    static bool IsPointNearNewPoints(const Point3D& p, const bool& is_creation=false);

    /**
     * @brief Check whether point visiable from node holds for the supplied state.
     * @param[in] p P geometry in the coordinate system of the other supplied geometry values.
     * @param[in] node_ptr Graph node used as node ptr in the connectivity or route calculation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsPointVisiableFromNode(const Point3D& p, const NavNodePtr& node_ptr);

    /**
     * @brief Count radius neighbors of a finite Cartesian point in the supplied search tree.
     * @param[in] p P exposing `x`, `y`, `z`.
     * @param[in] radius Radius value in the representation given by `const float& radius`.
     * @param[in] KdTree Kd tree exposing `radiusSearch`.
     * @return The `std::size_t` result computed from the accepted input values.
     */
    static std::size_t PointInXCounter(const Point3D& p,
                                       const float& radius,
                                       const PointKdTreePtr& KdTree);

    /**
     * @brief Count radius neighbors of a point in the current newly observed cloud.
     * @param[in] p P geometry in the coordinate system of the other supplied geometry values.
     * @param[in] radius Radius value in the representation given by `const float& radius`.
     * @return The result of `FARUtil::PointInXCounter(p, radius, FARUtil::kdtree_new_cloud_)`.
     */
    static std::size_t PointInNewCounter(const Point3D& p, const float& radius);

    /**
     * @brief Check whether type in stack holds for the supplied state.
     * @param[in] elem Elem value in the representation given by `const T& elem`.
     * @param[in] T_stack T stack elements in the ordering required by the declared container type.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    template <typename T>
    static bool IsTypeInStack(const T& elem, const std::vector<T>& T_stack) {
        if (std::find(T_stack.begin(), T_stack.end(), elem) != T_stack.end()) {
            return true;
        }
        return false;
    }

    /**
     * @brief Copy a cloud onto the XY plane and optionally downsample the flattened result.
     * @param[in] cloudIn Cloud in geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] cloudFlat Cloud flat exposing `points`.
     * @param[in] is_downsample Whether is downsample is selected for this operation.
     */
    static void Flat3DPointCloud(const PointCloudPtr& cloudIn, 
                                 const PointCloudPtr& cloudFlat,
                                 const bool& is_downsample=true);

    /**
     * @brief Extract free and obs cloud.
     * @param[in] newCloudIn New cloud in exposing `points`.
     * @param[in] freeCloudOut Free cloud out exposing `resize`, `points`.
     * @param[in] obsCloudOut Obs cloud out exposing `resize`, `points`.
     */
    static void ExtractFreeAndObsCloud(const PointCloudPtr& newCloudIn,
                                       const PointCloudPtr& freeCloudOut,
                                       const PointCloudPtr& obsCloudOut);

    /**
     * @brief Update kd trees.
     * @param[in] newObsCloud New obs cloud geometry in the coordinate system of the other supplied
     *   geometry values.
     */
    static void UpdateKdTrees(const PointCloudPtr& newObsCloud);

    /**
     * @brief Clear kd tree.
     * @param[in] cloud_ptr Cloud ptr exposing `resize`, `points`.
     * @param[in] kdTree_ptr Kd tree ptr exposing `setInputCloud`.
     */
    static void ClearKdTree(const PointCloudPtr& cloud_ptr,
                            const PointKdTreePtr& kdTree_ptr);

    /**
     * @brief Replace the configured difference.
     * @param v1 V1 elements in the ordering required by the declared container type.
     * @param v2 V2 elements in the ordering required by the declared container type.
     * @param[in,out] diff Diff elements in the ordering required by the declared container type.
     */
    static void SetDifference(std::vector<int>& v1, std::vector<int>& v2, std::vector<int>& diff);

    /**
     * @brief Check whether point in tolerated height holds for the supplied state.
     * @param[in] p P exposing `z`.
     * @param[in] height Physical height used by the supplied geometry; units follow the surrounding
     *   coordinate values.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    template <typename Point>
    static bool IsPointInToleratedHeight(const Point& p, const float& height=FARUtil::kTolerZ) {
        if (abs(p.z - FARUtil::robot_pos.z) < height) return true;
        return false;
    }

    /**
     * @brief Return -1, 0 or 1 according to whether the supplied value is negative, zero or
     *   positive.
     * @param[in] x X value in the representation given by `const _T x`.
     * @return The result of `x == 0 ? 0 : x < 0 ? -1 : 1`.
     */
    template <typename _T>
    static int Signum(const _T x) {
        return x == 0 ? 0 : x < 0 ? -1 : 1;
    }

    /**
     * @brief Copy Cartesian coordinates and intensity into a PCL point.
     * @param[in] point Point exposing `x`, `y`, `z`, `intensity`.
     * @return Current `pcl_point` value.
     */
    static PCLPoint Point3DToPCLPoint(const Point3D& point);

    /**
     * @brief Copy Cartesian coordinates into a ROS geometry point message.
     * @param[in] point Point exposing `x`, `y`, `z`.
     * @return Current `p` value.
     */
    static geometry_msgs::msg::Point Point3DToGeoMsgPoint(const Point3D& point);

    /**
     * @brief Compute the wrapped index used for cyclic polygon traversal.
     * @param[in] a A value in the representation given by `const int& a`.
     * @param[in] b B value in the representation given by `const int& b`.
     * @return The result of `(b + (a % b)) % b`.
     */
    static int Mod(const int& a, const int& b);

    /**
     * @brief Check whether same point3 d holds for the supplied state.
     * @param[in] p1 P1 geometry in the coordinate system of the other supplied geometry values.
     * @param[in] p2 P2 geometry in the coordinate system of the other supplied geometry values.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsSamePoint3D(const Point3D& p1, const Point3D& p2);

    /**
     * @brief Remove every occurrence of the specified navigation-node pointer from the retained
     *   stack.
     * @param[in] node_ptr Graph node used as node ptr in the connectivity or route calculation.
     * @param[in,out] node_stack Node stack exposing `erase`.
     */
    static void EraseNodeFromStack(const NavNodePtr& node_ptr,
                                   NodePtrStack& node_stack);

    /**
     * @brief Offset the angle represented by a cosine, clamp it to [0, pi], and return the
     *   resulting cosine.
     * @param[in] dot_value Dot value value in the representation given by `const float& dot_value`.
     * @param[in] is_large Whether is large is selected for this operation.
     * @param[in] noise Noise value in the representation given by `const float& noise`.
     * @return The result of `cos(margin_theta)`.
     */
    static float NoiseCosValue(const float& dot_value, const bool& is_large, const float& noise = FARUtil::kAngleNoise);

    /**
     * @brief Copy ground pcl.
     * @param[in] freeCloudIn Free cloud in geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in] freeCloudOut Free cloud out geometry in the coordinate system of the other
     *   supplied geometry values.
     */
    static void CopyGroundPCL(const PointCloudPtr& freeCloudIn,
                              const PointCloudPtr& freeCloudOut);

    /**
     * @brief Check whether out reduced dirs holds for the supplied state.
     * @param[in] diff_p Diff p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] surf_dirs Surf dirs geometry in the coordinate system of the other supplied
     *   geometry values.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsOutReducedDirs(const Point3D& diff_p,
                                 const PointPair& surf_dirs);

    /**
     * @brief Check whether out reduced dirs holds for the supplied state.
     * @param[in] diff_p Diff p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] node_ptr Graph node used as node ptr in the connectivity or route calculation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsOutReducedDirs(const Point3D& diff_p,
                                 const NavNodePtr& node_ptr);

    /**
     * @brief Check whether in coverage dir pairs holds for the supplied state.
     * @param[in] diff_p Diff p exposing `normalize_flat`, `norm_flat`.
     * @param[in] node_ptr Node ptr exposing `free_direct`, `surf_dirs`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsInCoverageDirPairs(const Point3D& diff_p,
                                     const NavNodePtr& node_ptr);

    /**
     * @brief Check whether in contour dir pairs holds for the supplied state.
     * @param[in] diff_p Diff p exposing `norm_flat`.
     * @param[in] surf_dirs Surf dirs exposing `first`, `second`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsInContourDirPairs(const Point3D& diff_p,
                                    const PointPair& surf_dirs);

    /**
     * @brief Expand angular noise when needed to cover the permitted lateral displacement at this
     *   distance.
     * @param[in] dist Dist value in the representation given by `const float& dist`.
     * @param[in] max_dist Max dist value in the representation given by `const float& max_dist`.
     * @param[in] angle_noise Angle noise value in the representation given by `const float&
     *   angle_noise`.
     * @return Current `margin_angle_noise` value.
     */
    static float MarginAngleNoise(const float& dist, 
                                  const float& max_dist,
                                  const float& angle_noise);

    /**
     * @brief Check whether vote true holds for the supplied state.
     * @param[in] votes Votes value in the representation given by `const std::deque<int>& votes`.
     * @param[in] is_balance Whether is balance is selected for this operation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsVoteTrue(const std::deque<int>& votes, const bool& is_balance=true);

    /**
     * @brief Find the insertion rank of a count in a descending vote-count sequence.
     * @param[in] c C value checked against `ordered_votes`.
     * @param[in] ordered_votes Ordered votes elements in the ordering required by the declared
     *   container type.
     * @return Current `idx` value.
     */
    static int VoteRankInVotes(const int& c, const std::vector<int>& ordered_votes);

    /**
     * @brief Check whether dirs converage holds for the supplied state.
     * @param[in] cur_directs Cur directs geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in] update_directs Update directs geometry in the coordinate system of the other
     *   supplied geometry values.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsDirsConverage(const PointPair& cur_directs,
                                const PointPair& update_directs);

    /**
     * @brief Append grid-spaced obstacle copies around each original cloud point, including
     *   optional extra Z inflation.
     * @param[in] obsCloudInOut Obs cloud in out exposing `resize`, `points`.
     * @param[in] resol Resol value in the representation given by `const float& resol`.
     * @param[in] inflate_size Inflate size value in the representation given by `const int&
     *   inflate_size`.
     * @param[in] deep_z_inflate Whether deep z inflate is selected for this operation.
     */
    static void InflateCloud(const PointCloudPtr& obsCloudInOut,
                             const float& resol,
                             const int& inflate_size,
                             const bool& deep_z_inflate);

    /**
     * @brief Order edges around the supplied center and orient each endpoint pair clockwise.
     * @param[in] center Center geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param edges Edges geometry in the coordinate system of the other supplied geometry values.
     */
    static void SortEdgesClockWise(const Point3D& center, std::vector<PointPair>& edges);

    /**
     * @brief Compare XY vectors by clockwise angle, breaking collinear ties by their squared
     *   distance.
     * @param[in] p1 P1 exposing `x`, `y`.
     * @param[in] p2 P2 exposing `x`, `y`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool ClockwiseLess(const Point3D& p1, const Point3D& p2);

    /**
     * @brief Order the endpoints of an edge clockwise relative to the supplied center.
     * @param[in] center Center geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in,out] edge Edge exposing `first`, `second`.
     */
    static void ClockwiseTwoPoints(const Point3D& center, PointPair& edge);

    /**
     * @brief Extract overlap cloud.
     * @param[in] cloudIn Cloud in geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] cloudRef Cloud ref geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in] cloudOverlapOut Cloud overlap out exposing `resize`, `points`.
     * @param[in] margin_ratio Margin ratio value in the representation given by `const float&
     *   margin_ratio`.
     */
    static void ExtractOverlapCloud(const PointCloudPtr& cloudIn,
                                    const PointCloudPtr& cloudRef,
                                    const PointCloudPtr& cloudOverlapOut,
                                    const float& margin_ratio=1.0);

    /**
     * @brief Remove overlap cloud.
     * @param[in] cloudInOut Cloud in out exposing `resize`, `points`.
     * @param[in] cloudRef Cloud ref geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in] is_copy_cloud Whether is copy cloud is selected for this operation.
     */
    static void RemoveOverlapCloud(const PointCloudPtr& cloudInOut,
                                   const PointCloudPtr& cloudRef,
                                   const bool& is_copy_cloud=false);

    /**
     * @brief Remove indices from cloud.
     * @param[in] outliers Outliers geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] cloudInOut Cloud in out geometry in the coordinate system of the other supplied
     *   geometry values.
     */
    static void RemoveIndicesFromCloud(const pcl::PointIndices::Ptr& outliers,
                                       const PointCloudPtr& cloudInOut);

    /**
     * @brief Approximate atan2(y, x) in radians with quadrant correction.
     * @param[in] y Y value in the representation given by `const float& y`.
     * @param[in] x X value in the representation given by `const float x`.
     * @return Current `th` value.
     */
    static float ApproxAtan2(const float& y, const float x);

    /**
     * @brief Compute the normalized dot product of two rays from the shared vertex.
     * @param[in] vertex Vertex geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] p1 P1 geometry in the coordinate system of the other supplied geometry values.
     * @param[in] p2 P2 geometry in the coordinate system of the other supplied geometry values.
     * @return The result of `dir1.norm_dot(dir2)`.
     */
    static float CosinTheta(const Point3D& vertex, const Point3D& p1, const Point3D& p2);

    /**
     * @brief Compute Euclidean distance between two image-plane points in pixels.
     * @param[in] pre_p Pre p exposing `x`, `y`.
     * @param[in] cur_p Cur p exposing `x`, `y`.
     * @return The result of `std::hypotf(pre_p.x - cur_p.x, pre_p.y - cur_p.y)`.
     */
    static float PixelDistance(const cv::Point2f& pre_p, const cv::Point2f& cur_p);

    /**
     * @brief Sum the angular differences between corresponding directions in two direction pairs.
     * @param[in] ref_dirs Ref dirs exposing `first`, `second`.
     * @param[in] compare_dirs Compare dirs exposing `first`, `second`.
     * @return The result of `a_d1 + a_d2`.
     */
    static float DirsDistance(const PointPair& ref_dirs, const PointPair& compare_dirs);

    /**
     * @brief Combine the paired surface directions into a normalized planar topology direction.
     * @param[in] dirs Dirs exposing `first`, `second`.
     * @param[in,out] _is_wall Whether is wall is selected for this operation.
     * @return The `Point3D` result computed from the accepted input values.
     */
    static Point3D SurfTopoDirect(const PointPair& dirs, bool& _is_wall);

    /**
     * @brief Combine the paired surface directions into a normalized planar topology direction.
     * @param[in] dirs Dirs geometry in the coordinate system of the other supplied geometry values.
     * @return The result of `FARUtil::SurfTopoDirect(dirs, UNUSE_iswall)`.
     */
    static Point3D SurfTopoDirect(const PointPair& dirs);

    /**
     * @brief Check whether at same layer holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `position`.
     * @param[in] node_ptr2 Node ptr2 exposing `position`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    template <typename NodeType1, typename NodeType2>
    static inline bool IsAtSameLayer(const NodeType1& node_ptr1, const NodeType2& node_ptr2) {
        if (FARUtil::IsMultiLayer && abs(node_ptr1->position.z - node_ptr2->position.z) > FARUtil::kTolerZ) {
            return false;
        }
        return true;
    }

    /**
     * @brief Average Cartesian points, returning the zero vector and a diagnostic for an empty
     *   stack.
     * @param[in] point_stack Point stack value in the representation given by `const T_vec&
     *   point_stack`.
     * @return The `Point3D` result computed from the accepted input values.
     */
    template <typename T_vec>
    static Point3D AveragePoints(const T_vec& point_stack) {
        Point3D mean_p(0,0,0);
        if (point_stack.empty()) {
            std::cout << "FARUtil: Averaging points fails, stack is empty" << std::endl;
            return mean_p;
        }
        for (const auto& pos : point_stack) {
            mean_p = mean_p + pos;
        }
        return mean_p / (float)point_stack.size();
    }

    /**
     * @brief Normalize accumulated direction pairs while excluding the pillar sentinel.
     * @param[in] dirs_stack Dirs stack geometry in the coordinate system of the other supplied
     *   geometry values.
     * @return The result of `PointPair(mean_dir1, mean_dir2)`.
     */
    static PointPair AverageDirs(const std::vector<PointPair>& dirs_stack);

    /**
     * @brief Count direction pairs equal to the downward pillar sentinel.
     * @param[in] dirs_stack Dirs stack geometry in the coordinate system of the other supplied
     *   geometry values.
     * @return Current `counter` value.
     */
    static std::size_t CounterOfPillar(const std::deque<PointPair>& dirs_stack);

    /**
     * @brief Compute XY distance to the nearest point of a finite line segment.
     * @param[in] p P exposing `x`, `y`.
     * @param[in] line Line exposing `first`, `second`.
     * @return The result of `sqrt(dx * dx + dy * dy)`.
     */
    static float DistanceToLineSeg2D(const Point3D& p, const PointPair& line);

    /**
     * @brief Align the ordering of paired directions with the supplied reference pair.
     * @param[in] ref_dir Ref dir exposing `first`, `second`.
     * @param[in,out] dirInOUt Dir in o ut exposing `first`, `second`.
     */
    static void CorrectDirectOrder(const PointPair& ref_dir, PointPair& dirInOUt);

    /**
     * @brief Create points around center.
     * @param[in] center_p Center p exposing `x`, `y`, `z`.
     * @param[in] radius Radius value in the representation given by `const float& radius`.
     * @param[in] resol Resol value in the representation given by `const float& resol`.
     * @param[in,out] points_stack Points stack exposing `resize`.
     * @param[in] is_sort Whether is sort is selected for this operation.
     */
    static void CreatePointsAroundCenter(const Point3D& center_p, 
                                         const float& radius,
                                         const float& resol,
                                         PointStack& points_stack,
                                         const bool& is_sort=true);

    /**
     * @brief Estimate a consensus Cartesian position and count its supporting samples.
     * @param[in] pos_filter_stack Pos filter stack geometry in the coordinate system of the other
     *   supplied geometry values.
     * @param[in] margin Margin value in the representation given by `const float& margin`.
     * @param[in,out] inlier_size Inlier size value in the representation given by `std::size_t&
     *   inlier_size`.
     * @return The result of `FARUtil::AveragePoints(inlier_stack)`.
     */
    static Point3D RANSACPoisiton(const std::deque<Point3D>& pos_filter_stack, const float& margin, std::size_t& inlier_size);

    /**
     * @brief Estimate consensus surface directions and count their supporting samples.
     * @param[in] surf_dirs_stack Surf dirs stack geometry in the coordinate system of the other
     *   supplied geometry values.
     * @param[in] margin Margin value in the representation given by `const float& margin`.
     * @param[in,out] inlier_size Inlier size value in the representation given by `std::size_t&
     *   inlier_size`.
     * @return The `PointPair` result computed from the accepted input values.
     */
    static PointPair RANSACSurfDirs(const std::deque<PointPair>& surf_dirs_stack, const float& margin, std::size_t& inlier_size);

    /**
     * @brief Measure the planar perpendicular distance to the supplied line segment.
     * @param[in] start_p Start p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] end_p End p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] cur_p Cur p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @return The result of `sin(acos(dot_value)) * diff_p.norm_flat()`.
     */
    static float VerticalDistToLine2D(const Point3D& start_p, 
                                      const Point3D& end_p, 
                                      const Point3D& cur_p);

    /**
     * @brief Check whether in cylinder holds for the supplied state.
     * @param[in] start_p Start p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] end_p End p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] cur_p Cur p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] radius Radius value in the representation given by `const float& radius`.
     * @param[in] is_2D Whether is 2 d is selected for this operation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsInCylinder(const Point3D& start_p, 
                             const Point3D& end_p, 
                             const Point3D& cur_p,
                             const float& radius,
                             const bool& is_2D=false);

    /**
     * @brief Measure overlap between the supplied planar line segments.
     * @param[in] line1 Line1 exposing `first`, `second`.
     * @param[in] line2 Line2 exposing `first`, `second`.
     * @return The `float` result computed from the accepted input values.
     */
    static float LineMatchPercentage(const PointPair& line1, const PointPair& line2);

    /**
     * @brief Estimate the contour surface direction from neighboring contour endpoints.
     * @param[in] end_p End p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] start_p Start p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] center_p Center p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] radius Radius value in the representation given by `const float& radius`.
     * @return The `Point3D` result computed from the accepted input values.
     */
    static Point3D ContourSurfDirs(const Point3D& end_p, 
                                   const Point3D& start_p, 
                                   const Point3D& center_p,
                                   const float& radius);

    /**
     * @brief Check whether out reach node holds for the supplied state.
     * @param[in] node_ptr Node ptr exposing `connect_nodes`, `contour_connects`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsOutReachNode(const NavNodePtr& node_ptr);

    /**
     * @brief Check whether point in local range holds for the supplied state.
     * @param[in] p P geometry in the coordinate system of the other supplied geometry values.
     * @param[in] is_large_h Whether is large h is selected for this operation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsPointInLocalRange(const Point3D& p, const bool& is_large_h=false);

    /**
     * @brief Check whether point in margin range holds for the supplied state.
     * @param[in] p P geometry in the coordinate system of the other supplied geometry values.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsPointInMarginRange(const Point3D& p);

    /**
     * @brief Check whether node in local range holds for the supplied state.
     * @param[in] node_ptr Node ptr exposing `position`.
     * @param[in] is_large_h Whether is large h is selected for this operation.
     * @return The result of `IsPointInLocalRange(node_ptr->position, is_large_h)`.
     */
    static bool IsNodeInLocalRange(const NavNodePtr& node_ptr, const bool& is_large_h=false) {
        return IsPointInLocalRange(node_ptr->position, is_large_h);
    }

    /**
     * @brief Check whether node in extend match range holds for the supplied state.
     * @param[in] node_ptr Node ptr exposing `position`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsNodeInExtendMatchRange(const NavNodePtr& node_ptr) {
        if (FARUtil::IsPointInToleratedHeight(node_ptr->position, FARUtil::kTolerZ * 1.5f) && (node_ptr->position - FARUtil::odom_pos).norm() < FARUtil::kSensorRange) {
            return true;
        }
        return false;
    }

    /**
     * @brief Check whether free nav node holds for the supplied state.
     * @param[in] node_ptr Node ptr exposing `is_odom`, `is_navpoint`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsFreeNavNode(const NavNodePtr& node_ptr) {
        if (node_ptr->is_odom || node_ptr->is_navpoint) return true;
        return false;
    }

    /**
     * @brief Check whether static node holds for the supplied state.
     * @param[in] node_ptr Node ptr exposing `is_odom`, `is_goal`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsStaticNode(const NavNodePtr& node_ptr) {
        if (node_ptr->is_odom || node_ptr->is_goal) return true;
        return false;
    }

    /**
     * @brief Check whether outside goal holds for the supplied state.
     * @param[in] node_ptr Node ptr exposing `is_goal`, `is_navpoint`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsOutsideGoal(const NavNodePtr& node_ptr) {
        if (node_ptr->is_goal && !node_ptr->is_navpoint) return true;
        return false;
    }

    /**
     * @brief Clamp a scalar to the symmetric interval defined by the supplied range.
     * @param[in] value Value value in the representation given by `const float& value`.
     * @param[in] range Range value in the representation given by `float range`.
     * @return The result of `std::min(std::max(-range, value), range)`.
     */
    static float ClampAbsRange(const float& value, float range) {
        range = abs(range);
        return std::min(std::max(-range, value), range);
    }

    /**
     * @brief Normalize the planar coordinates while preserving the declared point representation.
     * @param[in] p P geometry in the coordinate system of the other supplied geometry values.
     * @return Current `return_p` value.
     */
    template <typename Point>
    static Point NormalizePXY(const Point& p) {
        Point return_p = p;
        const float norm = std::hypotf(return_p.x, return_p.y);
        if (norm > FARUtil::kEpsilon) {
            return_p.x /= norm, return_p.y /= norm;
        } else {
            if (FARUtil::IsDebug) std::cout << "FARUtil: Point XY normalization fails, vector norm is too small." << std::endl;
        }
        return return_p;
    }

    /**
     * @brief Test a planar point against the supplied polygon boundary.
     * @param[in] poly Poly geometry in the coordinate system of the other supplied geometry values.
     * @param[in] p P exposing `y`, `x`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    template <typename Point>
    static bool PointInsideAPoly(const std::vector<Point>& poly, const Point& p) {
        // By Randolph Franklin, https://www.eecs.umich.edu/courses/eecs380/HANDOUTS/PROJ2/InsidePoly.html
        int i, j, c = 0;
        int npol = poly.size();
        if (npol < 3) {
            if (FARUtil::IsDebug) std::cout << "FARUtil: The vertices number of a polygon is less than 3." <<std::endl;
            return false;
        }
        for (i = 0, j = npol-1; i < npol; j = i++) {
            const Point vetex1 = poly[i];
            const Point vetex2 = poly[j];
        if ((((vetex1.y <= p.y) && (p.y < vetex2.y)) ||
             ((vetex2.y <= p.y) && (p.y < vetex1.y))) &&
            (p.x < (vetex2.x - vetex1.x) * (p.y - vetex1.y) / (vetex2.y - vetex1.y) + vetex1.x))
            c = !c;
        }
        return c;
    }

    /**
     * @brief Check whether convex point holds for the supplied state.
     * @param[in] poly_ptr Poly ptr exposing `vertices`, `is_robot_inside`.
     * @param[in] ev_p Ev p geometry in the coordinate system of the other supplied geometry values.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    template <typename Point>
    static bool IsConvexPoint(const PolygonPtr& poly_ptr, const Point& ev_p) {
        if (FARUtil::PointInsideAPoly(poly_ptr->vertices, ev_p) != poly_ptr->is_robot_inside) {
            return true;
        } 
        return false;
    }
    

};



#endif
