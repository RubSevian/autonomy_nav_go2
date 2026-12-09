/**
 * @file map_handler.h
 * @brief Map handler interfaces, state and value helpers.
 */
#ifndef MAP_HANDLER_H
#define MAP_HANDLER_H

#include "utility.h"

/**
 * @brief Cloud type states and diagnostic values.
 */
enum CloudType {
    FREE_CLOUD = 0,
    OBS_CLOUD  = 1
};

/**
 * @brief Map handler params state and value representation used by this component.
 */
struct MapHandlerParams {
    MapHandlerParams() = default;
    float sensor_range;
    float floor_height;
    float cell_length;
    float cell_height;
    float grid_max_length;
    float grid_max_height;
    // local terrain height map
    float height_voxel_dim;
};

/**
 * @brief Spatial terrain/obstacle evidence retained for graph and collision queries.
 */
class MapHandler {

public:
    MapHandler() = default;
    ~MapHandler() = default;

    /**
     * @brief Initialize configured component state and its middleware or geometry dependencies.
     * @param[in] params Params value in the representation given by `const MapHandlerParams&
     *   params`.
     */
    void Init(const MapHandlerParams& params);
    /**
     * @brief Replace the configured map origin.
     * @param[in] robot_pos Robot pos exposing `x`, `y`, `z`.
     */
    void SetMapOrigin(const Point3D& robot_pos);

    /**
     * @brief Update robot position.
     * @param[in] odom_pos Odom pos exposing `x`, `y`, `z`.
     */
    void UpdateRobotPosition(const Point3D& odom_pos);

    /**
     * @brief Associate navigation-node heights with the retained terrain estimate.
     * @param[in] nodes Graph node used as nodes in the connectivity or route calculation.
     */
    void AdjustNodesHeight(const NodePtrStack& nodes);

    /**
     * @brief Associate contour-node heights with the retained terrain estimate.
     * @param[in] ctnodes Graph node used as ctnodes in the connectivity or route calculation.
     */
    void AdjustCTNodeHeight(const CTNodeStack& ctnodes);

    /**
     * @brief Estimate terrain height beneath the supplied point and report whether it matched
     *   terrain evidence.
     * @param[in] p P exposing `x`, `y`, `z`.
     * @param[out] is_matched Output flag set true when the radius search finds terrain samples,
     *   otherwise false.
     * @param[in] is_search Whether is search is selected for this operation.
     * @return The `float` result computed from the accepted input values.
     */
    static float TerrainHeightOfPoint(const Point3D& p, 
                                      bool& is_matched, 
                                      const bool& is_search);

    /**
     * @brief Check whether nav point on terrain neighbor holds for the supplied state.
     * @param[in] p P exposing `z`, `x`, `y`.
     * @param[in] is_extend Whether is extend is selected for this operation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsNavPointOnTerrainNeighbor(const Point3D& p, const bool& is_extend);

    /**
     * @brief Find the nearest retained terrain-height association for a navigation point.
     * @param[in] point Point exposing `z`, `x`, `y`.
     * @param[in,out] is_associated Whether is associated is selected for this operation.
     * @return The `float` result computed from the accepted input values.
     */
    static float NearestTerrainHeightofNavPoint(const Point3D& point, bool& is_associated);

    /**
     * @brief Calculate the terrain height of a given point and radius around it
     * @param p A given position
     * @param radius The radius distance around the given posiitn p
     * @param[out] minH The mininal terrain height in the radius
     * @param[out] maxH The maximal terrain height in the radius
     * @return The average terrain height
     * @param[out] is_matched Output flag set true when the radius search finds terrain samples, otherwise false.
     */
    template <typename Position>
    static inline float NearestHeightOfRadius(const Position& p, const float& radius, float& minH, float& maxH, bool& is_matched) {
        std::vector<int> pIdxK;
        std::vector<float> pdDistK;
        PCLPoint pcl_p;
        pcl_p.x = p.x, pcl_p.y = p.y, pcl_p.z = 0.0f, pcl_p.intensity = 0.0f;
        minH = maxH = p.z;
        is_matched = false;
        if (kdtree_terrain_clould_->radiusSearch(pcl_p, radius, pIdxK, pdDistK) > 0) {
            float avgH = kdtree_terrain_clould_->getInputCloud()->points[pIdxK[0]].intensity;
            minH = maxH = avgH;
            for (std::size_t i=1; i<pIdxK.size(); i++) {
                const float temp = kdtree_terrain_clould_->getInputCloud()->points[pIdxK[i]].intensity;
                if (temp < minH) minH = temp;
                if (temp > maxH) maxH = temp;
                avgH += temp;
            }
            avgH /= (float)pIdxK.size();
            is_matched = true;
            return avgH;
        }
        return p.z;
    }

    /** Update global cloud grid with incoming clouds 
     * @param CloudInOut incoming cloud ptr and output valid in range points
    */
    /**
     * @brief Update global cloud grid with incoming clouds.
     * @param[in] obsCloudInOut Obs cloud in out exposing `points`.
     */
    void UpdateObsCloudGrid(const PointCloudPtr& obsCloudInOut);
    /**
     * @brief Update free cloud grid.
     * @param[in] freeCloudIn Free cloud in exposing `points`.
     */
    void UpdateFreeCloudGrid(const PointCloudPtr& freeCloudIn);
    /**
     * @brief Update terrain height grid.
     * @param[in] freeCloudIn Free cloud in geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in] terrainHeightOut Terrain height out geometry in the coordinate system of the other
     *   supplied geometry values.
     */
    void UpdateTerrainHeightGrid(const PointCloudPtr& freeCloudIn, const PointCloudPtr& terrainHeightOut);

    /** Extract Surrounding Free & Obs clouds 
     * @param SurroundCloudOut output surrounding cloud ptr
    */
    /**
     * @brief Extract Surrounding Free & Obs clouds.
     * @param[in] obsCloudOut Obs cloud out geometry in the coordinate system of the other supplied
     *   geometry values.
     */
    void GetSurroundObsCloud(const PointCloudPtr& obsCloudOut);
    /**
     * @brief Read the current surround free cloud.
     * @param[in] freeCloudOut Free cloud out geometry in the coordinate system of the other
     *   supplied geometry values.
     */
    void GetSurroundFreeCloud(const PointCloudPtr& freeCloudOut);

    /** Extract Surrounding Free & Obs clouds 
     * @param center the position of the grid that want to extract
     * @param cloudOut output cloud ptr
     * @param type choose free or obstacle cloud for extraction
     * @param is_large whether or not using the surrounding cells
    */
    /**
     * @brief Extract Surrounding Free & Obs clouds.
     * @param[in] center Center exposing `x`, `y`, `z`.
     * @param[in] CloudOut Cloud out geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in] type Type point cloud used by this filtering or geometry operation.
     * @param[in] is_large Whether is large is selected for this operation.
     */
    void GetCloudOfPoint(const Point3D& center, 
                         const PointCloudPtr& CloudOut, 
                         const CloudType& type,
                         const bool& is_large);

    /**
     * Get neihbor cells center positions
     * @param[out] neighbor_centers neighbor centers stack
    */
    /**
     * @brief Get neihbor cells center positions.
     * @param[in,out] neighbor_centers Neighbor centers geometry in the coordinate system of the
     *   other supplied geometry values.
     */
    void GetNeighborCeilsCenters(PointStack& neighbor_centers);

    /**
     * Get neihbor cells center positions
     * @param[out] occupancy_centers occupanied cells center stack
    */
    /**
     * @brief Get neihbor cells center positions.
     * @param[in,out] occupancy_centers Occupancy centers geometry in the coordinate system of the
     *   other supplied geometry values.
     */
    void GetOccupancyCeilsCenters(PointStack& occupancy_centers);

    /**
     * Remove pointcloud from grid map
     * @param obsCloud obstacle cloud points that need to be removed
    */
    /**
     * @brief Remove pointcloud from grid map.
     * @param[in] obsCloud Obs cloud exposing `points`.
     */
    void RemoveObsCloudFromGrid(const PointCloudPtr& obsCloud);

    /**
     * @brief Reset Current Grip Map Clouds
     */
    void ResetGripMapCloud();

    /**
     * @brief Clear the cells that from the robot position to the given position
     * @param point Give point location
     */
    void ClearObsCellThroughPosition(const Point3D& point);

private:
    MapHandlerParams map_params_;
    int neighbor_Lnum_, neighbor_Hnum_;
    Eigen::Vector3i robot_cell_sub_;
    int INFLATE_N;
    bool is_init_ = false;
    PointCloudPtr flat_terrain_cloud_;
    static PointKdTreePtr kdtree_terrain_clould_;

    /**
     * @brief Find the nearest retained terrain height and its squared query distance.
     * @param[in] p P exposing `x`, `y`, `z`.
     * @param[in,out] dist_square Dist square value in the representation given by `float&
     *   dist_square`.
     * @return The `float` result computed from the accepted input values.
     */
    template <typename Position>
    static inline float NearestHeightOfPoint(const Position& p, float& dist_square) {
        // Find the nearest node in graph
        std::vector<int> pIdxK(1);
        std::vector<float> pdDistK(1);
        PCLPoint pcl_p;
        dist_square = FARUtil::kINF;
        pcl_p.x = p.x, pcl_p.y = p.y, pcl_p.z = 0.0f, pcl_p.intensity = 0.0f;
        if (kdtree_terrain_clould_->nearestKSearch(pcl_p, 1, pIdxK, pdDistK) > 0) {
            pcl_p = kdtree_terrain_clould_->getInputCloud()->points[pIdxK[0]];
            dist_square = pdDistK[0];
            return pcl_p.intensity;
        }
        return p.z;
    }

    /**
     * @brief Replace the configured terrain height grid origin.
     * @param[in] robot_pos Robot pos exposing `x`, `y`.
     */
    void SetTerrainHeightGridOrigin(const Point3D& robot_pos);

    /**
     * @brief Classify retained terrain cells for the planner traversability representation.
     * @param[in] terrainHeightOut Terrain height out exposing `points`.
     */
    void TraversableAnalysis(const PointCloudPtr& terrainHeightOut);

    /**
     * @brief Copy terrain evidence into its planar projection used by connectivity checks.
     * @param[in] terrainRef Terrain ref exposing `points`.
     * @param[in,out] terrainFlatOut Terrain flat out exposing `resize`, `points`.
     */
    inline void AssignFlatTerrainCloud(const PointCloudPtr& terrainRef, PointCloudPtr& terrainFlatOut) {
        const int N = terrainRef->size();
        terrainFlatOut->resize(N);
        for (int i = 0; i<N; i++) {
            PCLPoint pcl_p = terrainRef->points[i];
            pcl_p.intensity = pcl_p.z, pcl_p.z = 0.0f;
            terrainFlatOut->points[i] = pcl_p;
        }
    }

    /**
     * @brief Enumerate neighboring planar grid cells within the supplied expansion radius.
     * @param[in] csub Csub geometry in the coordinate system of the other supplied geometry values.
     * @param[in,out] subs Subs geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] n N value in the representation given by `const int& n`.
     */
    inline void Expansion2D(const Eigen::Vector3i& csub, std::vector<Eigen::Vector3i>& subs, const int& n) {
        subs.clear();
        for (int ix=-n; ix<=n; ix++) {
            for (int iy=-n; iy<=n; iy++) {
                Eigen::Vector3i sub = csub;
                sub.x() += ix, sub.y() += iy;
                subs.push_back(sub); 
            }
        }
    }

    /**
     * @brief Collect neighboring obstacle cells together with their terrain associations.
     * @param[in,out] neighbor_obs Neighbor obs exposing `insert`.
     * @param[in,out] extend_terrain_obs Extend terrain obs exposing `insert`.
     */
    void ObsNeighborCloudWithTerrain(std::unordered_set<int>& neighbor_obs,
                                     std::unordered_set<int>& extend_terrain_obs);

    std::unordered_set<int> neighbor_free_indices_;        // surrounding free cloud grid indices stack
    static std::unordered_set<int> neighbor_obs_indices_;  // surrounding obs cloud grid indices stack
    static std::unordered_set<int> extend_obs_indices_;    // extended surrounding obs cloud grid indices stack

    std::vector<int> global_visited_induces_;
    std::vector<int> util_obs_modified_list_;
    std::vector<int> util_free_modified_list_;
    std::vector<int> util_remove_check_list_;
    static std::vector<int> terrain_grid_occupy_list_;
    static std::vector<int> terrain_grid_traverse_list_;

    
    static std::unique_ptr<grid_ns::Grid<PointCloudPtr>> world_free_cloud_grid_;
    static std::unique_ptr<grid_ns::Grid<PointCloudPtr>> world_obs_cloud_grid_;
    static std::unique_ptr<grid_ns::Grid<std::vector<float>>> terrain_height_grid_;
 
};

#endif