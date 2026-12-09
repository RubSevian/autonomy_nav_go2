/**
 * @file laserMapping.cpp
 * @brief Laser mapping component implementation and executable support.
 */
#include <omp.h>
#include <mutex>
#include <math.h>
#include <thread>
#include <fstream>
#include <csignal>
#include <unistd.h>
#include <Python.h>
#include <so3_math.h>
#include <Eigen/Core>
#include <atomic>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>

#include <rclcpp/rclcpp.hpp>
#include <tf2/transform_datatypes.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>


#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
// #include <livox_ros_driver/CustomMsg.h>
#include <nav_msgs/msg/odometry.hpp>
#include "odom_publication_gate.h"
#include "velocity_observation.hpp"
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "IMU_Processing.hpp"
#include "parameters.h"
#include "bounded_sensor_queue.hpp"
#include "stage_timing.hpp"
#include <std_msgs/msg/string.hpp>
#include <sstream>
#include "Estimator.h"

#define MAXN (720000)
#define PUBFRAME_PERIOD (20)

const float MOV_THRESHOLD = 1.5f;

mutex mtx_buffer;
condition_variable sig_buffer;

string root_dir = ROOT_DIR;

int feats_down_size = 0;
int time_log_counter = 0;
int scan_count = 0;
int publish_count = 0;
size_t dropped_lidar_scans = 0;
size_t dropped_imu_samples = 0;
point_lio::StageTiming callback_timing, executor_timing, sync_timing, scan_timing;
point_lio::StageTiming prepare_timing, downsample_timing, estimation_timing, map_timing, publish_timing;

int frame_ct = 0;
double time_update_last = 0.0;
double time_current = 0.0;
double time_predict_last_const = 0.0;
double t_last = 0.0;

shared_ptr<ImuProcess> p_imu(new ImuProcess());
bool init_map = false;
bool flg_first_scan = true;
PointCloudXYZI::Ptr ptr_con(new PointCloudXYZI());

double T1[MAXN];
double s_plot[MAXN];
double s_plot2[MAXN];
double s_plot3[MAXN];
double s_plot11[MAXN];

double match_time = 0;
double solve_time = 0;
double propag_time = 0;
double update_time = 0;

bool lidar_pushed = false;
bool flg_reset = false;
bool flg_exit = false;

vector<BoxPointType> cub_needrm;

deque<PointCloudXYZI::Ptr> lidar_buffer;
deque<double> time_buffer;
deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_deque;
rclcpp::Clock::SharedPtr mapping_clock;
int64_t last_odom_header_ns = 0;
int64_t last_odom_publish_ns = 0;
size_t odom_published = 0, odom_published_stale = 0, odom_publication_skipped = 0;
double max_odom_publication_age_s = 0.0;
rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr velocity_pub;
size_t velocity_published = 0, velocity_invalid = 0;

PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body_space(new PointCloudXYZI());
PointCloudXYZI::Ptr init_feats_world(new PointCloudXYZI());

pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

V3D euler_cur;

MeasureGroup Measures;

sensor_msgs::msg::Imu imu_last, imu_next;
nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::PoseStamped msg_body_pose;

std::unique_ptr<tf2_ros::TransformBroadcaster> tf_br;

/**
 * @brief Record process shutdown requested by the delivered POSIX signal.
 * @param[in] sig Sig value in the representation given by `int sig`.
 */
void SigHandle(int sig)
{
    flg_exit = true;
    printf("catch sig %d", sig);
    sig_buffer.notify_all();
}


/**
 * @brief Write the current LiDAR/IMU state to the supplied diagnostic stream.
 * @param fp Fp value in the representation given by `FILE *fp`.
 */
inline void dump_lio_state_to_log(FILE *fp)
{
    V3D rot_ang;
    if (!use_imu_as_input)
    {
        rot_ang = SO3ToEuler(kf_output.x_.rot);
    }
    else
    {
        rot_ang = SO3ToEuler(kf_input.x_.rot);
    }

    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));
    if (use_imu_as_input)
    {

        fprintf(fp, "%lf %lf %lf ", kf_input.x_.pos(0), kf_input.x_.pos(1), kf_input.x_.pos(2));
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.vel(0), kf_input.x_.vel(1), kf_input.x_.vel(2));
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.bg(0), kf_input.x_.bg(1), kf_input.x_.bg(2));
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.ba(0), kf_input.x_.ba(1), kf_input.x_.ba(2));
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.gravity(0), kf_input.x_.gravity(1), kf_input.x_.gravity(2));
    }
    else
    {
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.pos(0), kf_output.x_.pos(1), kf_output.x_.pos(2));
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.vel(0), kf_output.x_.vel(1), kf_output.x_.vel(2));
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.bg(0), kf_output.x_.bg(1), kf_output.x_.bg(2));
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.ba(0), kf_output.x_.ba(1), kf_output.x_.ba(2));
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.gravity(0), kf_output.x_.gravity(1), kf_output.x_.gravity(2));
    }
    fprintf(fp, "\r\n");
    fflush(fp);
}


/**
 * @brief Transform one LiDAR-frame point through the configured LiDAR-to-IMU extrinsics.
 * @param[in] pi Pi exposing `x`, `y`, `z`, `intensity`.
 * @param[out] po Po exposing `x`, `y`, `z`, `intensity`.
 */
void pointBodyLidarToIMU(PointType const *const pi, PointType *const po)
{

    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu;
    if (extrinsic_est_en)
    {
        if (!use_imu_as_input)
        {
            p_body_imu = kf_output.x_.offset_R_L_I.normalized() * p_body_lidar + kf_output.x_.offset_T_L_I;
        }
        else
        {
            p_body_imu = kf_input.x_.offset_R_L_I.normalized() * p_body_lidar + kf_input.x_.offset_T_L_I;
        }
    }
    else
    {
        p_body_imu = Lidar_R_wrt_IMU * p_body_lidar + Lidar_T_wrt_IMU;
    }

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);

    po->intensity = pi->intensity;
}

int points_cache_size = 0;
/**
 * @brief Collect deferred point removals from the spatial map cache.
 */
void points_cache_collect()
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    points_cache_size = points_history.size();
}


BoxPointType LocalMap_Points;
bool Localmap_Initialized = false;
/**
 * @brief Maintain the local map region around the current estimator field of view.
 */
void lasermap_fov_segment()
{
    cub_needrm.shrink_to_fit();

    V3D pos_LiD;
    if (use_imu_as_input)
    {
        pos_LiD = kf_input.x_.pos + kf_input.x_.rot.normalized() * Lidar_T_wrt_IMU;
    }
    else
    {
        pos_LiD = kf_output.x_.pos + kf_output.x_.rot.normalized() * Lidar_T_wrt_IMU;
    }

    if (!Localmap_Initialized)
    {
        for (int i = 0; i < 3; i++)
        {
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }

    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++)
    {
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE)
            need_move = true;
    }

    if (!need_move)
        return;
    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points;
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD - 1)));
    for (int i = 0; i < 3; i++)
    {
        tmp_boxpoints = LocalMap_Points;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE)
        {
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.emplace_back(tmp_boxpoints);
        }
        else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE)
        {
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.emplace_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    points_cache_collect();
    if (cub_needrm.size() > 0)
        int kdtree_delete_counter = ikdtree.Delete_Point_Boxes(cub_needrm);
}


/**
 * @brief Accept an incoming standard cloud and retain its original measurement timing.
 * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
 *   callback.
 */
void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
    point_lio::StageTimer callback_timer(callback_timing);
    // std::cout << "standard_pcl_cbk() run once!\n";

    mtx_buffer.lock();

    scan_count++;

    double preprocess_start_time = omp_get_wtime();

    if (get_time_in_sec(msg->header.stamp) < last_timestamp_lidar)
    {
        static rclcpp::Clock warning_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(rclcpp::get_logger("pointlio_mapping"), warning_clock, 5000,
                            "Discarding out-of-order LiDAR stamp (not clearing estimator)");

        mtx_buffer.unlock();
        sig_buffer.notify_all();
        return;
    }

    last_timestamp_lidar = get_time_in_sec(msg->header.stamp);

    PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
    PointCloudXYZI::Ptr ptr_div(new PointCloudXYZI());

    double time_div = get_time_in_sec(msg->header.stamp);

    p_pre->process(msg, ptr);

    // std::cout << "ptr->points.size() = " << ptr->points.size() << std::endl;

    if (cut_frame)
    {

        sort(ptr->points.begin(), ptr->points.end(), time_list);

        for (int i = 0; i < ptr->size(); i++)
        {

            ptr_div->push_back(ptr->points[i]);

            if (ptr->points[i].curvature / double(1000) + get_time_in_sec(msg->header.stamp) - time_div > cut_frame_time_interval)
            {
                if (ptr_div->size() < 1)
                    continue;

                PointCloudXYZI::Ptr ptr_div_i(new PointCloudXYZI());
                *ptr_div_i = *ptr_div;

                lidar_buffer.push_back(ptr_div_i);

                time_buffer.push_back(time_div);
                time_div += ptr->points[i].curvature / double(1000);
                ptr_div->clear();
            }
        }

        if (!ptr_div->empty())
        {
            lidar_buffer.push_back(ptr_div);

            time_buffer.push_back(time_div);
        }
    }
    else if (con_frame)
    {

        if (frame_ct == 0)
        {
            time_con = last_timestamp_lidar;
        }

        if (frame_ct < con_frame_num)
        {
            for (int i = 0; i < ptr->size(); i++)
            {
                ptr->points[i].curvature += (last_timestamp_lidar - time_con) * 1000;
                ptr_con->push_back(ptr->points[i]);
            }
            frame_ct++;
        }

        else
        {
            PointCloudXYZI::Ptr ptr_con_i(new PointCloudXYZI());
            *ptr_con_i = *ptr_con;
            lidar_buffer.push_back(ptr_con_i);
            double time_con_i = time_con;
            time_buffer.push_back(time_con_i);
            ptr_con->clear();
            frame_ct = 0;
        }
    }
    else
    {
        lidar_buffer.emplace_back(ptr);
        time_buffer.emplace_back(get_time_in_sec(msg->header.stamp));
    }
    dropped_lidar_scans += point_lio::TrimLidarQueue(
        lidar_buffer, time_buffer, size_t(lidar_buffer_capacity), lidar_pushed);
    if (dropped_lidar_scans > 0 && dropped_lidar_scans % 100 == 0)
        RCLCPP_WARN(rclcpp::get_logger("pointlio_mapping"), "Dropped %zu stale LiDAR scans", dropped_lidar_scans);
    s_plot11[scan_count % MAXN] = omp_get_wtime() - preprocess_start_time;
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}


/**
 * @brief Accept an incoming IMU sample while retaining its original measurement timestamp.
 * @param[in] msg_in Msg in exposing `header`.
 */
void imu_cbk(const sensor_msgs::msg::Imu::ConstSharedPtr msg_in)
{

    publish_count++;

    sensor_msgs::msg::Imu::Ptr msg(new sensor_msgs::msg::Imu(*msg_in));

    msg->header.stamp = get_ros_time(get_time_in_sec(msg_in->header.stamp) - time_lag_imu_to_lidar);

    double timestamp = get_time_in_sec(msg->header.stamp);

    mtx_buffer.lock();

    if (timestamp <= last_timestamp_imu)
    {
        static rclcpp::Clock warning_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(rclcpp::get_logger("pointlio_mapping"), warning_clock, 5000,
                            "Discarding duplicate/out-of-order IMU stamp (not clearing estimator)");

        mtx_buffer.unlock();
        sig_buffer.notify_all();
        return;
    }

    imu_deque.emplace_back(msg);
    dropped_imu_samples += point_lio::TrimImuQueue(imu_deque, size_t(imu_buffer_capacity));
    if (dropped_imu_samples > 0 && dropped_imu_samples % 1000 == 0)
        RCLCPP_WARN(rclcpp::get_logger("pointlio_mapping"), "Dropped %zu stale IMU samples", dropped_imu_samples);

    last_timestamp_imu = timestamp;

    mtx_buffer.unlock();
    sig_buffer.notify_all();
}


/**
 * @brief Assemble a LiDAR scan with its corresponding IMU measurement interval.
 * @param[in,out] meas Meas exposing `lidar`, `lidar_beg_time`, `lidar_last_time`, `imu`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool sync_packages(MeasureGroup &meas)
{

    if (!imu_en)
    {
        if (!lidar_buffer.empty())
        {

            meas.lidar = lidar_buffer.front();
            meas.lidar_beg_time = time_buffer.front();
            time_buffer.pop_front();
            lidar_buffer.pop_front();

            if (meas.lidar->points.size() < 1)
            {
                cout << "lose lidar" << std::endl;
                return false;
            }

            double end_time = meas.lidar->points.back().curvature;
            for (auto pt : meas.lidar->points)
            {
                if (pt.curvature > end_time)
                {
                    end_time = pt.curvature;
                }
            }
            lidar_end_time = meas.lidar_beg_time + end_time / double(1000);

            meas.lidar_last_time = lidar_end_time;

            return true;
        }
        return false;
    }

    if (lidar_buffer.empty() || imu_deque.empty())
    {
        return false;
    }

    /*** push a lidar scan ***/
    if (!lidar_pushed)
    {

        meas.lidar = lidar_buffer.front();

        if (meas.lidar->points.size() < 1)
        {
            cout << "lose lidar" << endl;
            lidar_buffer.pop_front();
            time_buffer.pop_front();
            return false;
        }

        meas.lidar_beg_time = time_buffer.front();

        double end_time = meas.lidar->points.back().curvature;
        for (auto pt : meas.lidar->points)
        {
            if (pt.curvature > end_time)
            {
                end_time = pt.curvature;
            }
        }
        lidar_end_time = meas.lidar_beg_time + end_time / double(1000);

        meas.lidar_last_time = lidar_end_time;
        lidar_pushed = true;
    }

    if (last_timestamp_imu < lidar_end_time)
    {
        return false;
    }

    // Only new initialization samples belong to this scan. Working propagation
    // consumes imu_deque directly and does not need a retained startup batch.
    meas.imu.clear();
    /*** push imu data, and pop from imu buffer ***/
    if (p_imu->imu_need_init_)
    {
        double imu_time = get_time_in_sec(imu_deque.front()->header.stamp);
        while ((!imu_deque.empty()) && (imu_time < lidar_end_time))
        {
            imu_time = get_time_in_sec(imu_deque.front()->header.stamp);
            if (imu_time > lidar_end_time)
                break;
            meas.imu.emplace_back(imu_deque.front());
            imu_last = imu_next;
            imu_next = *(imu_deque.front());
            imu_deque.pop_front();
        }
    }
    else if (!init_map)
    {
        double imu_time = get_time_in_sec(imu_deque.front()->header.stamp);

        while ((!imu_deque.empty()) && (imu_time < lidar_end_time))
        {
            imu_time = get_time_in_sec(imu_deque.front()->header.stamp);
            if (imu_time > lidar_end_time)
                break;
            imu_last = imu_next;
            imu_next = *(imu_deque.front());
            imu_deque.pop_front();
        }
    }

    lidar_buffer.pop_front();
    time_buffer.pop_front();
    lidar_pushed = false;
    return true;
}


/**
 * @brief Insert the current accepted scan geometry into the retained incremental map.
 */
void map_incremental()
{
    PointVector PointToAdd;
    PointVector PointNoNeedDownsample;
    PointToAdd.reserve(feats_down_size);
    PointNoNeedDownsample.reserve(feats_down_size);

    for (int i = 0; i < feats_down_size; i++)
    {
        if (!Nearest_Points[i].empty())
        {
            const PointVector &points_near = Nearest_Points[i];
            bool need_add = true;
            PointType downsample_result, mid_point;
            mid_point.x = floor(feats_down_world->points[i].x / filter_size_map_min) * filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.y = floor(feats_down_world->points[i].y / filter_size_map_min) * filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.z = floor(feats_down_world->points[i].z / filter_size_map_min) * filter_size_map_min + 0.5 * filter_size_map_min;
            /* If the nearest points is definitely outside the downsample box */
            if (fabs(points_near[0].x - mid_point.x) > 1.732 * filter_size_map_min || fabs(points_near[0].y - mid_point.y) > 1.732 * filter_size_map_min || fabs(points_near[0].z - mid_point.z) > 1.732 * filter_size_map_min)
            {
                PointNoNeedDownsample.emplace_back(feats_down_world->points[i]);
                continue;
            }
            /* Check if there is a point already in the downsample box */
            float dist = calc_dist<float>(feats_down_world->points[i], mid_point);
            for (int readd_i = 0; readd_i < points_near.size(); readd_i++)
            {
                /* Those points which are outside the downsample box should not be considered. */
                if (fabs(points_near[readd_i].x - mid_point.x) < 0.5 * filter_size_map_min && fabs(points_near[readd_i].y - mid_point.y) < 0.5 * filter_size_map_min && fabs(points_near[readd_i].z - mid_point.z) < 0.5 * filter_size_map_min)
                {
                    need_add = false;
                    break;
                }
            }
            if (need_add)
                PointToAdd.emplace_back(feats_down_world->points[i]);
        }
        else
        {

            PointNoNeedDownsample.emplace_back(feats_down_world->points[i]);
        }
    }
    int add_point_size = ikdtree.Add_Points(PointToAdd, true);
    ikdtree.Add_Points(PointNoNeedDownsample, false);
}

/**
 * @brief Publish init kdtree.
 * @param[in] pubLaserCloudFullRes Pub laser cloud full res exposing `publish`.
 */
void publish_init_kdtree(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFullRes)
{
    int size_init_ikdtree = ikdtree.size();
    PointCloudXYZI::Ptr laserCloudInit(new PointCloudXYZI(size_init_ikdtree, 1));

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    PointVector().swap(ikdtree.PCL_Storage);
    ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);

    laserCloudInit->points = ikdtree.PCL_Storage;
    pcl::toROSMsg(*laserCloudInit, laserCloudmsg);

    laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
    laserCloudmsg.header.frame_id = "camera_init";
    pubLaserCloudFullRes->publish(laserCloudmsg);
}


PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI(500000, 1));
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
/**
 * @brief Publish frame world.
 * @param[in] pubLaserCloudFullRes Pub laser cloud full res exposing `publish`.
 */
void publish_frame_world(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFullRes)
{
    if (scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(feats_down_body);
        int size = laserCloudFullRes->points.size();

        PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {

            laserCloudWorld->points[i].x = feats_down_world->points[i].x;
            laserCloudWorld->points[i].y = feats_down_world->points[i].y;
            laserCloudWorld->points[i].z = feats_down_world->points[i].z;
            laserCloudWorld->points[i].intensity = feats_down_world->points[i].intensity;
        }
        sensor_msgs::msg::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);

        laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
        laserCloudmsg.header.frame_id = "camera_init";
        pubLaserCloudFullRes->publish(laserCloudmsg);
        publish_count -= PUBFRAME_PERIOD;
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    if (pcd_save_en)
    {
        int size = feats_down_world->points.size();
        PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            laserCloudWorld->points[i].x = feats_down_world->points[i].x;
            laserCloudWorld->points[i].y = feats_down_world->points[i].y;
            laserCloudWorld->points[i].z = feats_down_world->points[i].z;
            laserCloudWorld->points[i].intensity = feats_down_world->points[i].intensity;
        }

        *pcl_wait_save += *laserCloudWorld;

        static int scan_wait_num = 0;
        scan_wait_num++;
        if (pcl_wait_save->size() > 0 && pcd_save_interval > 0 && scan_wait_num >= pcd_save_interval)
        {
            pcd_index++;
            string all_points_dir(string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
            pcl::PCDWriter pcd_writer;
            cout << "current scan saved to /PCD/" << all_points_dir << endl;
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
            pcl_wait_save->clear();
            scan_wait_num = 0;
        }
    }
}


/**
 * @brief Publish frame body.
 * @param[in] pubLaserCloudFull_body Pub laser cloud full body exposing `publish`.
 */
void publish_frame_body(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_body)
{
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        pointBodyLidarToIMU(&feats_undistort->points[i],
                            &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
    laserCloudmsg.header.frame_id = "body";
    pubLaserCloudFull_body->publish(laserCloudmsg);
    publish_count -= PUBFRAME_PERIOD;
}

/**
 * @brief Replace the configured posestamp.
 * @param[in,out] out Out exposing `position`, `orientation`.
 */
template <typename T>
void set_posestamp(T &out)
{
    if (!use_imu_as_input)
    {
        out.position.x = kf_output.x_.pos(0);
        out.position.y = kf_output.x_.pos(1);
        out.position.z = kf_output.x_.pos(2);
        out.orientation.x = kf_output.x_.rot.coeffs()[0];
        out.orientation.y = kf_output.x_.rot.coeffs()[1];
        out.orientation.z = kf_output.x_.rot.coeffs()[2];
        out.orientation.w = kf_output.x_.rot.coeffs()[3];
    }
    else
    {
        out.position.x = kf_input.x_.pos(0);
        out.position.y = kf_input.x_.pos(1);
        out.position.z = kf_input.x_.pos(2);
        out.orientation.x = kf_input.x_.rot.coeffs()[0];
        out.orientation.y = kf_input.x_.rot.coeffs()[1];
        out.orientation.z = kf_input.x_.rot.coeffs()[2];
        out.orientation.w = kf_input.x_.rot.coeffs()[3];
    }
}

// Optional diagnostic output-model trace. Never changes prediction/publication gates.
std::atomic<bool> filter_trace_enabled{false};
rclcpp::Publisher<std_msgs::msg::String>::SharedPtr filter_trace_pub;
/**
 * @brief Publish filter trace.
 * @param[in] stage Stage text used by this operation.
 * @param[in] target_time Target time value in the representation given by `double target_time`.
 * @param[in] dt Elapsed integration or control period in seconds.
 * @param[in] valid Whether the caller reports that the associated measurement passed its validity
 *   checks.
 */
void publish_filter_trace(const char* stage, double target_time, double dt, bool valid=true)
{
    if (!filter_trace_enabled || !filter_trace_pub || filter_trace_pub->get_subscription_count()==0) return;
    static uint64_t sequence=0;
    const auto& state=kf_output.get_x();
    std::ostringstream out;
    out << std::setprecision(17) << "{\"sequence\":" << ++sequence
        << ",\"stage\":\"" << stage << "\",\"target_time_s\":" << target_time
        << ",\"dt_s\":" << dt << ",\"valid\":" << (valid ? "true" : "false")
        << ",\"frame\":\"camera_init\",\"reference\":\"Point-LIO state origin\"";
    auto vector = [&out](const char* name,const auto& v) {
        out << ",\"" << name << "\":[";
        for (int i=0;i<v.size();++i) { if(i) out << ','; if(std::isfinite(v[i])) out << v[i]; else out << "null"; }
        out << ']';
    };
    vector("position",state.pos); vector("velocity",state.vel);
    vector("angular_velocity",state.omg); vector("acceleration",state.acc);
    vector("gravity",state.gravity); vector("gyro_bias",state.bg); vector("accel_bias",state.ba);
    vector("quaternion_xyzw",state.rot.coeffs());
    const auto covariance=kf_output.get_P().diagonal().eval();
    vector("covariance_diagonal",covariance);
    out << '}';
    std_msgs::msg::String message;message.data=out.str();filter_trace_pub->publish(message);
}

/**
 * @brief Publish odometry.
 * @param[in] pubOdomAftMapped Pub odom aft mapped exposing `publish`.
 */
void publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped)
{
    static OdomPublicationGate publication_gate(odometry_max_publish_rate_hz);
    if (publish_odometry_without_downsample) {
        const auto now_steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        if (!publication_gate.ShouldPublish(now_steady_ns)) {
            ++odom_publication_skipped;
            return;
        }
    }
    odomAftMapped.header.frame_id = "camera_init";
    odomAftMapped.child_frame_id = "aft_mapped";
    if (publish_odometry_without_downsample)
    {
        odomAftMapped.header.stamp = get_ros_time(time_current);
    }
    else
    {
        odomAftMapped.header.stamp = get_ros_time(lidar_end_time);
    }
    set_posestamp(odomAftMapped.pose.pose);

    // Separate measured-velocity channel: legacy odometry consumers include
    // pathFollower's angular-rate slowdown logic. Diagnostics must not change it.
    // Only state_output contains an estimated angular rate with joint covariance.
    if (!use_imu_as_input && velocity_pub) {
        point_lio_diagnostics::BodyVelocity observation;
        const auto& state = kf_output.get_x();
        if (point_lio_diagnostics::outputBodyVelocity(
                state.rot.normalized().toRotationMatrix(), state.vel, state.omg,
                kf_output.get_P(), observation)) {
            geometry_msgs::msg::TwistWithCovarianceStamped velocity;
            velocity.header.stamp = odomAftMapped.header.stamp;
            velocity.header.frame_id = "aft_mapped";
            auto& twist = velocity.twist.twist;
            twist.linear.x = observation.value(0);
            twist.linear.y = observation.value(1);
            twist.linear.z = observation.value(2);
            twist.angular.x = observation.value(3);
            twist.angular.y = observation.value(4);
            twist.angular.z = observation.value(5);
            for (int row = 0; row < 6; ++row)
                for (int col = 0; col < 6; ++col)
                    velocity.twist.covariance[row * 6 + col] = observation.covariance(row, col);
            velocity_pub->publish(velocity);
            ++velocity_published;
        } else {
            ++velocity_invalid;
        }
    }

    last_odom_header_ns = rclcpp::Time(odomAftMapped.header.stamp).nanoseconds();
    last_odom_publish_ns = mapping_clock->now().nanoseconds();
    const double publication_age = (last_odom_publish_ns - last_odom_header_ns) / 1.e9;
    ++odom_published;
    if (publication_age > timing_warn_age_s || publication_age < 0) ++odom_published_stale;
    max_odom_publication_age_s = std::max(max_odom_publication_age_s, publication_age);
    pubOdomAftMapped->publish(odomAftMapped);
    if (!use_imu_as_input)
        publish_filter_trace("odometry_publish", get_time_in_sec(odomAftMapped.header.stamp), 0.);

    geometry_msgs::msg::TransformStamped trans_odom_to_base;
    trans_odom_to_base.transform.translation.x = odomAftMapped.pose.pose.position.x;
    trans_odom_to_base.transform.translation.y = odomAftMapped.pose.pose.position.y;
    trans_odom_to_base.transform.translation.z = odomAftMapped.pose.pose.position.z;
    trans_odom_to_base.transform.rotation.w = odomAftMapped.pose.pose.orientation.w;
    trans_odom_to_base.transform.rotation.x = odomAftMapped.pose.pose.orientation.x;
    trans_odom_to_base.transform.rotation.y = odomAftMapped.pose.pose.orientation.y;
    trans_odom_to_base.transform.rotation.z = odomAftMapped.pose.pose.orientation.z;
    trans_odom_to_base.header = odomAftMapped.header;
    trans_odom_to_base.child_frame_id = odomAftMapped.child_frame_id;
    tf_br->sendTransform(trans_odom_to_base);
}

/**
 * @brief Publish path.
 * @param[in] pubPath Pub path exposing `publish`.
 */
void publish_path(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
    set_posestamp(msg_body_pose.pose);

    msg_body_pose.header.stamp = get_ros_time(lidar_end_time);
    msg_body_pose.header.frame_id = "camera_init";
    static int jjj = 0;
    jjj++;

    {
        path.poses.emplace_back(msg_body_pose);
        pubPath->publish(path);
    }
}

/**
 * @brief Run mapping.
 * @return The result of `0`.
 */
int RunMapping()
{
    auto node = rclcpp::Node::make_shared("laserMapping");
    // A clock epoch reset invalidates the EKF, map and all sensor queues, not
    // just last_timestamp_*. Exit cleanly; simulation launch respawns this node.
    std::atomic<bool> time_reset_requested{false};
    rclcpp::JumpHandler::SharedPtr time_jump_handler;
    if (node->declare_parameter<bool>("restart_on_time_jump", false)) {
        rcl_jump_threshold_t threshold{};
        threshold.min_backward.nanoseconds = -500000000;
        time_jump_handler = node->get_clock()->create_jump_callback(nullptr,
            [&time_reset_requested](const rcl_time_jump_t&) { time_reset_requested = true; }, threshold);
    }

    readParameters(node);
    filter_trace_enabled=node->declare_parameter<bool>("trace.enabled",false);
    filter_trace_pub=node->create_publisher<std_msgs::msg::String>("/point_lio/state_trace",rclcpp::SensorDataQoS());
    auto trace_parameter_callback=node->add_on_set_parameters_callback(
        [](const std::vector<rclcpp::Parameter>& parameters) {
            rcl_interfaces::msg::SetParametersResult result;result.successful=true;
            for (const auto& parameter:parameters) if(parameter.get_name()=="trace.enabled") {
                if(parameter.get_type()!=rclcpp::ParameterType::PARAMETER_BOOL) {
                    result.successful=false;result.reason="trace.enabled must be boolean";return result;
                }
            }
            for (const auto& parameter:parameters) if(parameter.get_name()=="trace.enabled") filter_trace_enabled=parameter.as_bool();
            return result;
        });
    cout << "lidar_type: " << lidar_type << endl << flush;

    path.header.stamp = get_ros_time(lidar_end_time);
    path.header.frame_id = "camera_init";

    int frame_num = 0;
    double aver_time_consu = 0,
           aver_time_icp = 0,
           aver_time_match = 0,
           aver_time_incre = 0,
           aver_time_solve = 0,
           aver_time_propag = 0;
    std::time_t startTime, endTime;

    double FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
    double HALF_FOV_COS = cos((FOV_DEG) * 0.5 * PI_M / 180.0);

    memset(point_selected_surf, true, sizeof(point_selected_surf));

    downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
    downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);

    Lidar_T_wrt_IMU << VEC_FROM_ARRAY(extrinT);
    Lidar_R_wrt_IMU << MAT_FROM_ARRAY(extrinR);

    if (extrinsic_est_en)
    {

        if (!use_imu_as_input)
        {
            kf_output.x_.offset_R_L_I = Lidar_R_wrt_IMU;
            kf_output.x_.offset_T_L_I = Lidar_T_wrt_IMU;
        }

        else
        {
            kf_input.x_.offset_R_L_I = Lidar_R_wrt_IMU;
            kf_input.x_.offset_T_L_I = Lidar_T_wrt_IMU;
        }
    }

    p_imu = std::make_shared<ImuProcess>(imu_init_samples);
    p_imu->lidar_type = p_pre->lidar_type = lidar_type;
    p_imu->imu_en = imu_en;

    kf_input.init_dyn_share_modified(get_f_input, df_dx_input, h_model_input);
    kf_output.init_dyn_share_modified_2h(get_f_output, df_dx_output, h_model_output, h_model_IMU_output);

    Eigen::Matrix<double, 24, 24> P_init = MD(24, 24)::Identity() * 0.01;
    P_init.block<3, 3>(21, 21) = MD(3, 3)::Identity() * 0.0001;
    P_init.block<6, 6>(15, 15) = MD(6, 6)::Identity() * 0.001;
    P_init.block<6, 6>(6, 6) = MD(6, 6)::Identity() * 0.0001;
    kf_input.change_P(P_init);

    Eigen::Matrix<double, 30, 30> P_init_output = MD(30, 30)::Identity() * 0.01;
    P_init_output.block<3, 3>(21, 21) = MD(3, 3)::Identity() * 0.0001;
    P_init_output.block<6, 6>(6, 6) = MD(6, 6)::Identity() * 0.0001;
    P_init_output.block<6, 6>(24, 24) = MD(6, 6)::Identity() * 0.001;
    kf_input.change_P(P_init);
    kf_output.change_P(P_init_output);

    Eigen::Matrix<double, 24, 24> Q_input = process_noise_cov_input();
    Eigen::Matrix<double, 30, 30> Q_output = process_noise_cov_output();

    tf_br = std::make_unique<tf2_ros::TransformBroadcaster>(*node);
    mapping_clock = node->get_clock();

    /*** debug record ***/
    FILE *fp = nullptr;
    string pos_log_dir = root_dir + "/Log/pos_log.txt";
    if (runtime_pos_log) fp = fopen(pos_log_dir.c_str(), "w");

    ofstream fout_out, fout_imu_pbp;
    if (runtime_pos_log) {
        fout_out.open(DEBUG_FILE_DIR("mat_out.txt"), ios::out);
        fout_imu_pbp.open(DEBUG_FILE_DIR("imu_pbp.txt"), ios::out);
    }

    /*** ROS subscribe initialization ***/
    
    auto sub_pcl = node->create_subscription<sensor_msgs::msg::PointCloud2>(lid_topic, rclcpp::SensorDataQoS().keep_last(lidar_subscription_depth), standard_pcl_cbk);

    auto sub_imu = node->create_subscription<sensor_msgs::msg::Imu>(imu_topic, rclcpp::SensorDataQoS().keep_last(imu_subscription_depth), imu_cbk);

    auto pubLaserCloudFullRes = node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", 1000);

    auto pubLaserCloudFullRes_body = node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered_body", 1000);


    auto pubLaserCloudMap = node->create_publisher<sensor_msgs::msg::PointCloud2>("/Laser_map", 1000);

    auto pubOdomAftMapped = node->create_publisher<nav_msgs::msg::Odometry>("/aft_mapped_to_init", 1000);
    velocity_pub = node->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
        "/point_lio/velocity", rclcpp::SensorDataQoS());

    auto pubPath = node->create_publisher<nav_msgs::msg::Path>("/path", 1000);

    auto timing_pub = node->create_publisher<std_msgs::msg::String>(timing_status_topic, 1);
    auto timing_timer = node->create_wall_timer(std::chrono::duration<double>(timing_status_period_s), [&] {
        const auto now_ns = node->get_clock()->now().nanoseconds();
        const auto mono_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
        std::ostringstream text;
        text << std::setprecision(15)
             << "{\"snapshot_mono_ns\":" << mono_ns
             << ",\"observed_ros_ns\":" << now_ns
             << ",\"lidar_queue_size\":" << lidar_buffer.size()
             << ",\"imu_queue_size\":" << imu_deque.size()
             << ",\"lidar_selected\":" << (lidar_pushed ? "true" : "false")
             << ",\"dropped_lidar_scans\":" << dropped_lidar_scans
             << ",\"dropped_imu_samples\":" << dropped_imu_samples
             << ",\"odom_published\":" << odom_published
             << ",\"velocity_supported\":" << (use_imu_as_input ? "false" : "true")
             << ",\"velocity_published\":" << velocity_published
             << ",\"velocity_invalid\":" << velocity_invalid
             << ",\"odom_publication_skipped\":" << odom_publication_skipped
             << ",\"odom_max_publish_rate_hz\":" << odometry_max_publish_rate_hz
             << ",\"odom_published_stale\":" << odom_published_stale
             << ",\"last_odom_header_ns\":" << last_odom_header_ns
             << ",\"last_odom_publish_ns\":" << last_odom_publish_ns
             << ",\"last_odom_age_s\":" << (last_odom_header_ns ? (now_ns-last_odom_header_ns)/1.e9 : -1.)
             << ",\"max_odom_publication_age_s\":" << max_odom_publication_age_s << "}";
        // Nested stages overlap intentionally: callback is inside executor;
        // prepare/downsample/estimation/map/publish are inside scan.
        auto body = text.str(); body.pop_back();
        text.str(""); text.clear(); text << body << ",\"stage_timing\":{";
        const std::pair<const char*, const point_lio::StageTiming*> stages[] = {
            {"lidar_callback", &callback_timing}, {"executor", &executor_timing},
            {"sync", &sync_timing}, {"scan", &scan_timing}, {"prepare", &prepare_timing},
            {"downsample_and_initial_map", &downsample_timing}, {"estimation", &estimation_timing},
            {"map_incremental", &map_timing}, {"publish_cloud_path", &publish_timing}};
        bool first = true;
        for (const auto& stage : stages) {
            if (!first) text << ",";
            first = false;
            text << "\"" << stage.first << "\":"; stage.second->Json(text);
        }
        text << "}}";
        std_msgs::msg::String message; message.data=text.str(); timing_pub->publish(message);
    });

    signal(SIGINT, SigHandle);

    // Reuse one executor; the free spin_some(node) creates one per call.
    rclcpp::executors::SingleThreadedExecutor input_executor;
    input_executor.add_node(node);
    rclcpp::Rate rate(5000);
    // SIGINT can invalidate the context between ok() and sleep().
    const auto sleep_rate = [&rate] {
      try { rate.sleep(); }
      catch (const std::runtime_error&) { if (rclcpp::ok()) throw; }
    };
    while (rclcpp::ok())
    {

        if (flg_exit)
            break;

        {
            point_lio::StageTimer executor_timer(executor_timing);
            input_executor.spin_some();
        }

        if (time_reset_requested) {
            RCLCPP_WARN(node->get_logger(), "[TIME_RESET] restarting Point-LIO with a fresh EKF, map and sensor queues");
            break;
        }

        bool synchronized;
        {
            point_lio::StageTimer sync_timer(sync_timing);
            synchronized = sync_packages(Measures);
        }
        if (!synchronized)
        {
            sleep_rate();
            continue;
        }

        point_lio::StageTimer scan_timer(scan_timing);
        point_lio::StageTimer stage_timer(prepare_timing);
        if (flg_first_scan)
        {
            first_lidar_time = Measures.lidar_beg_time;
            flg_first_scan = false;
            cout << "first lidar time" << first_lidar_time << endl;
        }

        if (flg_reset)
        {
            printf("reset when rosbag play back");
            p_imu->Reset();
            flg_reset = false;
            continue;
        }

        double t0, t1, t2, t3, t4, t5, match_start, solve_start;
        match_time = 0;
        solve_time = 0;
        propag_time = 0;
        update_time = 0;
        t0 = omp_get_wtime();

        p_imu->Process(Measures, feats_undistort);

        if (feats_undistort->empty() || feats_undistort == NULL)
        {
            continue;
        }

        if (imu_en)
        {
            if (!p_imu->gravity_align_)
            {
                while (!imu_deque.empty() && Measures.lidar_beg_time > get_time_in_sec(imu_next.header.stamp))
                {
                    imu_last = imu_next;
                    imu_next = *(imu_deque.front());
                    imu_deque.pop_front();
                }
                if (non_station_start)
                {
                    state_in.gravity << VEC_FROM_ARRAY(gravity_init);
                    state_out.gravity << VEC_FROM_ARRAY(gravity_init);
                    state_out.acc << VEC_FROM_ARRAY(gravity_init);
                    state_out.acc *= -1;
                }
                else
                {
                    state_in.gravity = -1 * p_imu->mean_acc * G_m_s2 / acc_norm;
                    state_out.gravity = -1 * p_imu->mean_acc * G_m_s2 / acc_norm;
                    state_out.acc = p_imu->mean_acc * G_m_s2 / acc_norm;
                }
                if (gravity_align)
                {
                    Eigen::Matrix3d rot_init;
                    p_imu->gravity_ << VEC_FROM_ARRAY(gravity);
                    p_imu->Set_init(state_in.gravity, rot_init);
                    state_in.gravity = state_out.gravity = p_imu->gravity_;
                    state_in.rot = state_out.rot = rot_init;
                    state_in.rot.normalize();
                    state_out.rot.normalize();
                    state_out.acc = -rot_init.transpose() * state_out.gravity;
                }
                kf_input.change_x(state_in);
                kf_output.change_x(state_out);
            }
        }
        else
        {
            if (!p_imu->gravity_align_)
            {
                state_in.gravity << VEC_FROM_ARRAY(gravity_init);
                state_out.gravity << VEC_FROM_ARRAY(gravity_init);
                state_out.acc << VEC_FROM_ARRAY(gravity_init);
                state_out.acc *= -1;
            }
        }

        /*** Segment the map in lidar FOV ***/
        lasermap_fov_segment();

        t1 = omp_get_wtime();
        stage_timer.Next(downsample_timing);
        if (space_down_sample)
        {
            downSizeFilterSurf.setInputCloud(feats_undistort);
            downSizeFilterSurf.filter(*feats_down_body);
            sort(feats_down_body->points.begin(), feats_down_body->points.end(), time_list);
        }
        else
        {
            feats_down_body = Measures.lidar;

            sort(feats_down_body->points.begin(), feats_down_body->points.end(), time_list);
        }
        time_seq = time_compressing<int>(feats_down_body);
        feats_down_size = feats_down_body->points.size();

        /*** initialize the map kdtree ***/
        if (!init_map)
        {
            if (ikdtree.Root_Node == nullptr)

            {
                ikdtree.set_downsample_param(filter_size_map_min);
            }

            feats_down_world->resize(feats_down_size);
            for (int i = 0; i < feats_down_size; i++)
            {
                pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
            }

            for (size_t i = 0; i < feats_down_world->size(); i++)
            {
                init_feats_world->points.emplace_back(feats_down_world->points[i]);
            }

            if (init_feats_world->size() < init_map_size)
                continue;

            ikdtree.Build(init_feats_world->points);
            init_map = true;

            publish_init_kdtree(pubLaserCloudMap);
            continue;
        }

        /*** ICP and Kalman filter update ***/

        normvec->resize(feats_down_size);
        feats_down_world->resize(feats_down_size);

        Nearest_Points.resize(feats_down_size);

        t2 = omp_get_wtime();
        stage_timer.Next(estimation_timing);

        /*** iterated state estimation ***/

        crossmat_list.resize(feats_down_size);
        pbody_list.resize(feats_down_size);

        for (size_t i = 0; i < feats_down_body->size(); i++)
        {

            V3D point_this(feats_down_body->points[i].x,
                           feats_down_body->points[i].y,
                           feats_down_body->points[i].z);
            pbody_list[i] = point_this;

            if (extrinsic_est_en)
            {
                if (!use_imu_as_input)
                {

                    point_this = kf_output.x_.offset_R_L_I.normalized() * point_this + kf_output.x_.offset_T_L_I;
                }
                else
                {

                    point_this = kf_input.x_.offset_R_L_I.normalized() * point_this + kf_input.x_.offset_T_L_I;
                }
            }
            else
            {
                point_this = Lidar_R_wrt_IMU * point_this + Lidar_T_wrt_IMU;
            }

           
            M3D point_crossmat;
            point_crossmat << SKEW_SYM_MATRX(point_this);
            crossmat_list[i]=point_crossmat;
        }

        if (!use_imu_as_input)
        {
            bool imu_upda_cov = false;
            effct_feat_num = 0;

            /**** point by point update ****/

            double pcl_beg_time = Measures.lidar_beg_time;
            idx = -1;
            for (k = 0; k < time_seq.size(); k++)
            {

                PointType &point_body = feats_down_body->points[idx + time_seq[k]];

                time_current = point_body.curvature / 1000.0 + pcl_beg_time;

                if (is_first_frame)
                {
                    if (imu_en)
                    {
                        while (!imu_deque.empty() && time_current > get_time_in_sec(imu_next.header.stamp))
                        {
                            imu_last = imu_next;
                            imu_next = *(imu_deque.front());
                            imu_deque.pop_front();
                        }

                        angvel_avr << imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;
                        acc_avr << imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z;

                    }
                    is_first_frame = false;
                    imu_upda_cov = true;
                    time_update_last = time_current;
                    time_predict_last_const = time_current;
                }

                if (imu_en)
                {
                    bool imu_comes = time_current > get_time_in_sec(imu_next.header.stamp);
                    while (imu_comes && !imu_deque.empty())
                    {
                        imu_upda_cov = true;
                        angvel_avr << imu_next.angular_velocity.x, imu_next.angular_velocity.y, imu_next.angular_velocity.z;
                        acc_avr << imu_next.linear_acceleration.x, imu_next.linear_acceleration.y, imu_next.linear_acceleration.z;

                        /*** covariance update ***/
                        imu_last = imu_next;
                        imu_next = *(imu_deque.front());
                        imu_deque.pop_front();
                        double dt = get_time_in_sec(imu_last.header.stamp) - time_predict_last_const;
                        publish_filter_trace("predict_imu_before",get_time_in_sec(imu_last.header.stamp),dt);
                        kf_output.predict(dt, Q_output, input_in, true, false);
                        publish_filter_trace("predict_imu_after",get_time_in_sec(imu_last.header.stamp),dt);
                        time_predict_last_const = get_time_in_sec(imu_last.header.stamp);
                        imu_comes = time_current > get_time_in_sec(imu_next.header.stamp);

                        {
                            double dt_cov = get_time_in_sec(imu_last.header.stamp) - time_update_last;

                            if (dt_cov > 0.0)
                            {
                                time_update_last = get_time_in_sec(imu_last.header.stamp);
                                double propag_imu_start = omp_get_wtime();

                                kf_output.predict(dt_cov, Q_output, input_in, false, true);

                                propag_time += omp_get_wtime() - propag_imu_start;
                                double solve_imu_start = omp_get_wtime();
                                publish_filter_trace("imu_correct_before",get_time_in_sec(imu_last.header.stamp),0.);
                                kf_output.update_iterated_dyn_share_IMU();
                                publish_filter_trace("imu_correct_after",get_time_in_sec(imu_last.header.stamp),0.);
                                solve_time += omp_get_wtime() - solve_imu_start;
                            }
                        }
                    }
                }

                double dt = time_current - time_predict_last_const;
                double propag_state_start = omp_get_wtime();
                if (!prop_at_freq_of_imu)
                {
                    double dt_cov = time_current - time_update_last;
                    if (dt_cov > 0.0)
                    {
                        kf_output.predict(dt_cov, Q_output, input_in, false, true);
                        time_update_last = time_current;
                    }
                }
                publish_filter_trace("predict_lidar_before",time_current,dt);
                kf_output.predict(dt, Q_output, input_in, true, false);
                publish_filter_trace("predict_lidar_after",time_current,dt);
                propag_time += omp_get_wtime() - propag_state_start;
                time_predict_last_const = time_current;

                double t_update_start = omp_get_wtime();

                if (feats_down_size < 1)
                {
                    printf("No point, skip this scan!\n");
                    idx += time_seq[k];
                    continue;
                }
                publish_filter_trace("lidar_correct_before",time_current,0.);
                const bool lidar_update_valid=kf_output.update_iterated_dyn_share_modified();
                publish_filter_trace("lidar_correct_after",time_current,0.,lidar_update_valid);
                if (!lidar_update_valid)
                {
                    idx = idx + time_seq[k];
                    continue;
                }

                if (prop_at_freq_of_imu)
                {
                    double dt_cov = time_current - time_update_last;
                    if (!imu_en && (dt_cov >= imu_time_inte))
                    {
                        double propag_cov_start = omp_get_wtime();
                        kf_output.predict(dt_cov, Q_output, input_in, false, true);
                        imu_upda_cov = false;
                        time_update_last = time_current;
                        propag_time += omp_get_wtime() - propag_cov_start;
                    }
                }

                solve_start = omp_get_wtime();

                if (publish_odometry_without_downsample)
                {
                    /******* Publish odometry *******/

                    publish_odometry(pubOdomAftMapped);
                    if (runtime_pos_log)
                    {
                        state_out = kf_output.x_;
                        euler_cur = SO3ToEuler(state_out.rot);
                        fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_out.pos.transpose() << " " << state_out.vel.transpose()
                                 << " " << state_out.omg.transpose() << " " << state_out.acc.transpose() << " " << state_out.gravity.transpose() << " " << state_out.bg.transpose() << " " << state_out.ba.transpose() << " " << feats_undistort->points.size() << endl;
                    }
                }

                for (int j = 0; j < time_seq[k]; j++)
                {
                    PointType &point_body_j = feats_down_body->points[idx + j + 1];
                    PointType &point_world_j = feats_down_world->points[idx + j + 1];
                    pointBodyToWorld(&point_body_j, &point_world_j);
                }

                solve_time += omp_get_wtime() - solve_start;

                update_time += omp_get_wtime() - t_update_start;
                idx += time_seq[k];
            }
        }
        else
        {
            bool imu_prop_cov = false;
            effct_feat_num = 0;

            double pcl_beg_time = Measures.lidar_beg_time;
            idx = -1;
            for (k = 0; k < time_seq.size(); k++)
            {
                PointType &point_body = feats_down_body->points[idx + time_seq[k]];
                time_current = point_body.curvature / 1000.0 + pcl_beg_time;
                if (is_first_frame)
                {
                    while (!imu_deque.empty() && time_current > get_time_in_sec(imu_next.header.stamp))
                    {
                        imu_last = imu_next;
                        imu_next = *(imu_deque.front());
                        imu_deque.pop_front();
                    }
                    imu_prop_cov = true;

                    is_first_frame = false;
                    t_last = time_current;
                    time_update_last = time_current;

                    {
                        input_in.gyro << imu_last.angular_velocity.x,
                            imu_last.angular_velocity.y,
                            imu_last.angular_velocity.z;

                        input_in.acc << imu_last.linear_acceleration.x,
                            imu_last.linear_acceleration.y,
                            imu_last.linear_acceleration.z;

                        input_in.acc = input_in.acc * G_m_s2 / acc_norm;
                    }
                }

                while (!imu_deque.empty() && time_current > get_time_in_sec(imu_next.header.stamp))
                {
                    imu_last = imu_next;
                    imu_next = *(imu_deque.front());
                    imu_deque.pop_front();
                    input_in.gyro << imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;
                    input_in.acc << imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z;

                    input_in.acc = input_in.acc * G_m_s2 / acc_norm;
                    double dt = get_time_in_sec(imu_last.header.stamp) - t_last;

                    double dt_cov = get_time_in_sec(imu_last.header.stamp) - time_update_last;
                    if (dt_cov > 0.0)
                    {
                        kf_input.predict(dt_cov, Q_input, input_in, false, true);
                        time_update_last = get_time_in_sec(imu_last.header.stamp);
                    }
                    kf_input.predict(dt, Q_input, input_in, true, false);
                    t_last = get_time_in_sec(imu_last.header.stamp);
                    imu_prop_cov = true;
                }

                double dt = time_current - t_last;
                t_last = time_current;
                double propag_start = omp_get_wtime();

                if (!prop_at_freq_of_imu)
                {
                    double dt_cov = time_current - time_update_last;
                    if (dt_cov > 0.0)
                    {
                        kf_input.predict(dt_cov, Q_input, input_in, false, true);
                        time_update_last = time_current;
                    }
                }
                kf_input.predict(dt, Q_input, input_in, true, false);

                propag_time += omp_get_wtime() - propag_start;

                double t_update_start = omp_get_wtime();

                if (feats_down_size < 1)
                {
                    printf("No point, skip this scan!\n");

                    idx += time_seq[k];
                    continue;
                }
                if (!kf_input.update_iterated_dyn_share_modified())
                {
                    idx = idx + time_seq[k];
                    continue;
                }

                solve_start = omp_get_wtime();

                if (publish_odometry_without_downsample)
                {
                    /******* Publish odometry *******/

                    publish_odometry(pubOdomAftMapped);
                    if (runtime_pos_log)
                    {
                        state_in = kf_input.x_;
                        euler_cur = SO3ToEuler(state_in.rot);
                        fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_in.pos.transpose() << " " << state_in.vel.transpose()
                                 << " " << state_in.bg.transpose() << " " << state_in.ba.transpose() << " " << state_in.gravity.transpose() << " " << feats_undistort->points.size() << endl;
                    }
                }

                for (int j = 0; j < time_seq[k]; j++)
                {
                    PointType &point_body_j = feats_down_body->points[idx + j + 1];
                    PointType &point_world_j = feats_down_world->points[idx + j + 1];
                    pointBodyToWorld(&point_body_j, &point_world_j);
                }
                solve_time += omp_get_wtime() - solve_start;

                update_time += omp_get_wtime() - t_update_start;
                idx = idx + time_seq[k];
            }
        }

        /******* Publish odometry downsample *******/
        if (!publish_odometry_without_downsample)
        {
            publish_odometry(pubOdomAftMapped);
        }

        /*** add the feature points to map kdtree ***/
        t3 = omp_get_wtime();
        stage_timer.Next(map_timing);

        if (feats_down_size > 4)
        {
            map_incremental();
        }

        t5 = omp_get_wtime();
        stage_timer.Next(publish_timing);

        /******* Publish points *******/

        if (path_en)
            publish_path(pubPath);

        if (scan_pub_en || pcd_save_en)
            publish_frame_world(pubLaserCloudFullRes);

        if (scan_pub_en && scan_body_pub_en)
            publish_frame_body(pubLaserCloudFullRes_body);

        stage_timer.Stop();
        scan_timer.Stop();
        /*** Debug variables Logging ***/
        if (runtime_pos_log)
        {
            frame_num++;
            aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
            {
                aver_time_icp = aver_time_icp * (frame_num - 1) / frame_num + update_time / frame_num;
            }
            aver_time_match = aver_time_match * (frame_num - 1) / frame_num + (match_time) / frame_num;
            aver_time_solve = aver_time_solve * (frame_num - 1) / frame_num + solve_time / frame_num;
            aver_time_propag = aver_time_propag * (frame_num - 1) / frame_num + propag_time / frame_num;
            T1[time_log_counter] = Measures.lidar_beg_time;
            s_plot[time_log_counter] = t5 - t0;
            s_plot2[time_log_counter] = feats_undistort->points.size();
            s_plot3[time_log_counter] = aver_time_consu;
            time_log_counter++;
            printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f propogate: %0.6f \n", t1 - t0, aver_time_match, aver_time_solve, t3 - t1, t5 - t3, aver_time_consu, aver_time_icp, aver_time_propag);
            if (!publish_odometry_without_downsample)
            {
                if (!use_imu_as_input)
                {
                    state_out = kf_output.x_;
                    euler_cur = SO3ToEuler(state_out.rot);
                    fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_out.pos.transpose() << " " << state_out.vel.transpose()
                             << " " << state_out.omg.transpose() << " " << state_out.acc.transpose() << " " << state_out.gravity.transpose() << " " << state_out.bg.transpose() << " " << state_out.ba.transpose() << " " << feats_undistort->points.size() << endl;
                }
                else
                {
                    state_in = kf_input.x_;
                    euler_cur = SO3ToEuler(state_in.rot);
                    fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_in.pos.transpose() << " " << state_in.vel.transpose()
                             << " " << state_in.bg.transpose() << " " << state_in.ba.transpose() << " " << state_in.gravity.transpose() << " " << feats_undistort->points.size() << endl;
                }
            }
            dump_lio_state_to_log(fp);
        }

        sleep_rate();
    }

    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/

    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string file_name = string("scans.pcd");
        string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
        std::cout << "Saving map to file: " << all_points_dir << std::endl;
        pcl::PCDWriter pcd_writer;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    }
    fout_out.close();
    fout_imu_pbp.close();

    if (fp) fclose(fp);
    // Global TF broadcaster must release its DDS writer before the node/context.
    // All remaining local publishers/subscriptions leave scope before shutdown.
    tf_br.reset();

    return 0;
}

/**
 * @brief Run the laser mapping executable using its command-line and configuration inputs.
 * @param[in] argc Number of command-line arguments, including the executable name.
 * @param argv Command-line argument vector; mode and configuration choices are parsed by this
 *   executable.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    const int result = RunMapping();
    if (rclcpp::ok()) rclcpp::shutdown();
    return result;
}
