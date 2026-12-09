/**
 * @file scan_handler.h
 * @brief Scan handler interfaces, state and value helpers.
 */
#ifndef SCAN_HANDLER_H
#define SCAN_HANDLER_H

#include "utility.h"

/**
 * @brief Scan handler params state and value representation used by this component.
 */
struct ScanHandlerParams {
    ScanHandlerParams() = default;
    float terrain_range;
    float voxel_size;
    float ceil_height;
};

/**
 * @brief Grid status states and diagnostic values.
 */
enum GridStatus {
    EMPTY = 0,
    SCAN  = 1,
    OBS   = 2,
    RAY   = 3,
};

/**
 * @brief Current scan evidence and grid filtering used by navigation geometry.
 */
class ScanHandler {

public:
    ScanHandler() = default;
    ~ScanHandler() = default;

    /**
     * @brief Initialize configured component state and its middleware or geometry dependencies.
     * @param[in] params Params value in the representation given by `const ScanHandlerParams&
     *   params`.
     */
    void Init(const ScanHandlerParams& params);

    /**
     * @brief Update robot position.
     * @param[in] odom_pos Odom pos exposing `x`, `y`, `z`.
     */
    void UpdateRobotPosition(const Point3D& odom_pos);

    /**
     * @brief Replace the configured current scan cloud.
     * @param[in] scanCloudIn Scan cloud in exposing `points`.
     * @param[in] freeCloudIn Free cloud in geometry in the coordinate system of the other supplied
     *   geometry values.
     */
    void SetCurrentScanCloud(const PointCloudPtr& scanCloudIn, const PointCloudPtr& freeCloudIn);

    /**
     * @brief Replace the configured surround obs cloud.
     * @param[in] obsCloudIn Obs cloud in exposing `points`.
     * @param[in] is_fiWlter_cloud Whether is fi wlter cloud is selected for this operation.
     */
    void SetSurroundObsCloud(const PointCloudPtr& obsCloudIn, 
                             const bool& is_fiWlter_cloud=false);

    /**
     * @brief Extract dy obs cloud.
     * @param[in] cloudIn Cloud in exposing `points`.
     * @param[in] dyObsCloudOut Dy obs cloud out exposing `points`.
     */
    void ExtractDyObsCloud(const PointCloudPtr& cloudIn, const PointCloudPtr& dyObsCloudOut);

    /**
     * @brief Construct the point-cloud visualization of the selected grid cells.
     * @param[in] cloudOut Cloud out exposing `points`.
     * @param[in] type Type value in the representation given by `const GridStatus& type`.
     */
    void GridVisualCloud(const PointCloudPtr& cloudOut, const GridStatus& type);

    /**
     * @brief Reset initialized scan voxels to their initial occupancy-bit state.
     */
    void ReInitGrids();

    /**
     * @brief Convert a scan-grid linear index to its Cartesian voxel-center PCL point.
     * @param[in] ind Ind value in the representation given by `const int& ind`.
     * @return Current `pcl_p` value.
     */
    inline PCLPoint Ind2PCLPoint(const int& ind) {
        PCLPoint pcl_p;
        Eigen::Vector3d pos = voxel_grids_->Ind2Pos(ind);
        pcl_p.x = pos.x(), pcl_p.y = pos.y(), pcl_p.z = pos.z();
        return pcl_p;
    }

private:
    ScanHandlerParams scan_params_;
    Eigen::Vector3i center_sub_;
    int row_num_, col_num_, level_num_;
    bool is_grids_init_ = false;
    PCLPoint center_p_;
    // Set resolution for Velodyne LiDAR PUCK: https://www.amtechs.co.jp/product/VLP-16-Puck.pdf
    const float ANG_RES_Y = 2.0f/180.0f * M_PI; // vertical resolution 2 degree
    const float ANG_RES_X = 0.5f/180.0f * M_PI; // horizontal resolution 0.5 degree
    std::unique_ptr<grid_ns::Grid<char>> voxel_grids_;

    /**
     * @brief Replace the configured map origin.
     * @param[in] ori_robot_pos Ori robot pos geometry in the coordinate system of the other
     *   supplied geometry values.
     */
    void SetMapOrigin(const Point3D& ori_robot_pos);
    /**
     * @brief Replace the configured ray cloud.
     * @param[in] point_sub Point sub geometry in the coordinate system of the other supplied
     *   geometry values.
     */
    void SetRayCloud(const Eigen::Vector3i& point_sub);

};


#endif