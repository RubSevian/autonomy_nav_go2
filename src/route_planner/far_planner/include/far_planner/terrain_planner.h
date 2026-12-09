/**
 * @file terrain_planner.h
 * @brief Terrain planner interfaces, state and value helpers.
 */
#ifndef TERRIAN_PLANNER_H
#define TERRIAN_PLANNER_H

#include "utility.h"
#include "planner_visualizer.h"

/**
 * @brief Terrain planner params state and value representation used by this component.
 */
struct TerrainPlannerParams {
    TerrainPlannerParams() = default;
    std::string world_frame;
    float radius;
    float voxel_size;
    int   inflate_size;
};

/**
 * @brief Terrain node state and value representation used by this component.
 */
struct TerrainNode {
    TerrainNode() = default;
    int id;
    Point3D position;
    bool is_occupied;
    float fscore;
    float gscore;
    std::shared_ptr<TerrainNode> parent;
};

typedef std::shared_ptr<TerrainNode> TerrainNodePtr;
typedef std::vector<TerrainNode> TerrainNodeStack;


/**
 * @brief T nodeptr fcomp state and value representation used by this component.
 */
struct TNodeptr_fcomp
{
  /**
   * @brief Evaluate the comparison or hash functor for the supplied values.
   * @param[in] n1 N1 exposing `fscore`.
   * @param[in] n2 N2 exposing `fscore`.
   * @return The result of `n1->fscore > n2->fscore`.
   */
  bool operator()(const TerrainNodePtr& n1, const TerrainNodePtr& n2) const
  {
    return n1->fscore > n2->fscore;
  }
};

/**
 * @brief Terrain-grid traversal and height association used by route checks.
 */
class TerrainPlanner {

public:
    TerrainPlanner() = default;
    ~TerrainPlanner() = default;

    /**
     * @brief Initialize configured component state and its middleware or geometry dependencies.
     * @param[in] nh ROS node handle used to create the component interfaces and load its
     *   parameters.
     * @param[in] params Params value in the representation given by `const TerrainPlannerParams&
     *   params`.
     */
    void Init(const rclcpp::Node::SharedPtr nh, const TerrainPlannerParams& params);

    /**
     * @brief Update center node.
     * @param[in] node_ptr Node ptr exposing `position`.
     */
    void UpdateCenterNode(const NavNodePtr& node_ptr);

    /**
     * @brief Replace the configured local terrain obs cloud.
     * @param[in] obsCloudIn Obs cloud in exposing `points`.
     */
    void SetLocalTerrainObsCloud(const PointCloudPtr& obsCloudIn);

    /**
     * @brief Search initialized terrain cells between two positions and replace the output path on
     *   success.
     * @param[in] from_p From p exposing `x`, `y`.
     * @param[in] to_p To p exposing `x`, `y`.
     * @param[in,out] path Path geometry or filesystem path handled by this operation, as identified
     *   by its declared type.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool PlanPathFromPToP(const Point3D& from_p, const Point3D& to_p, PointStack& path);

    /**
     * @brief Plan a terrain path between the positions of two navigation nodes.
     * @param[in] node_from Node from exposing `position`.
     * @param[in] node_to Node to exposing `position`.
     * @param path Path geometry or filesystem path handled by this operation, as identified by its
     *   declared type.
     * @return The result of `PlanPathFromPToP(node_from->position, node_to->position, path)`.
     */
    inline bool PlanPathFromNodeToNode(const NavNodePtr& node_from, const NavNodePtr& node_to, PointStack& path) {
        return PlanPathFromPToP(node_from->position, node_to->position, path); 
    }

    /**
     * @brief Check whether point occupy holds for the supplied state.
     * @param[in] p P exposing `x`, `y`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline bool IsPointOccupy(const Point3D& p) {
        if (!is_grids_init_) return false;
        const Eigen::Vector3i sub = terrain_grids_->Pos2Sub(p.x, p.y, center_pos_.z);
        if (terrain_grids_->InRange(sub) && terrain_grids_->GetCell(sub)->is_occupied) {
            return true;
        }
        return false;
    }

    /**
     * @brief Publish accumulated terrain paths as line markers and clear the visualization stack.
     */
    void VisualPaths();

private:
    rclcpp::Node::SharedPtr nh_;
    TerrainPlannerParams tp_params_;
    int row_num_, col_num_;
    bool is_grids_init_ = false;
    NavNodePtr center_node_prt_ = NULL;
    Point3D center_pos_;
    std::vector<PointStack> viz_path_stack_;

    rclcpp::Publisher<Marker>::SharedPtr local_path_pub_; 
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr terrain_map_pub_;

    std::unique_ptr<grid_ns::Grid<TerrainNodePtr>> terrain_grids_;

    /**
     * @brief Extract path.
     * @param[in] end_ptr Graph node used as end ptr in the connectivity or route calculation.
     * @param[in,out] path Path geometry or filesystem path handled by this operation, as identified
     *   by its declared type.
     */
    void ExtractPath(const TerrainNodePtr& end_ptr, PointStack& path);

    /**
     * @brief Construct the point-cloud visualization of the selected grid cells.
     */
    void GridVisualCloud();

    /**
     * @brief Compute Euclidean distance between the two supplied graph-node positions.
     * @param[in] node_ptr1 Node ptr1 exposing `position`.
     * @param[in] node_ptr2 Node ptr2 exposing `position`.
     * @return The result of `(node_ptr1->position - node_ptr2->position).norm()`.
     */
    inline float EulerCost(const TerrainNodePtr& node_ptr1, const TerrainNodePtr& node_ptr2) {
        return (node_ptr1->position - node_ptr2->position).norm();
    }

    /**
     * @brief Allocate one terrain-node record per grid cell and retain each cell index as its node
     *   ID.
     */
    inline void AllocateGridNodes() {
        for (int i=0; i<terrain_grids_->GetCellNumber(); i++) {
            terrain_grids_->GetCell(i) = std::make_shared<TerrainNode>();
            terrain_grids_->GetCell(i)->id = i;
        }
    }

    /**
     * @brief Reset grids occupancy.
     */
    inline void ResetGridsOccupancy() {
        if (!is_grids_init_) return;
        for (int i=0; i<terrain_grids_->GetCellNumber(); i++) {
            terrain_grids_->GetCell(i)->is_occupied = false;
        }
    }

    /**
     * @brief Reset grids positions.
     */
    inline void ResetGridsPositions() {
        if (!is_grids_init_) return;
        for (int i=0; i<terrain_grids_->GetCellNumber(); i++) {
            terrain_grids_->GetCell(i)->position = Point3D(terrain_grids_->Ind2Pos(i));
        }
    }

    /**
     * @brief Reset grids plan status.
     */
    inline void ResetGridsPlanStatus() {
        if (!is_grids_init_) return;
        for (int i=0; i<terrain_grids_->GetCellNumber(); i++) {
            terrain_grids_->GetCell(i)->fscore = FARUtil::kINF;
            terrain_grids_->GetCell(i)->gscore = FARUtil::kINF;
            terrain_grids_->GetCell(i)->parent = NULL;
        }
    }

    /**
     * @brief Read the stored Cartesian position of a terrain-grid cell.
     * @param[in] ind Ind value in the representation given by `const int& ind`.
     * @return The result of `terrain_grids_->GetCell(ind)->position`.
     */
    inline Point3D Ind2Point3D(const int& ind) {
        return terrain_grids_->GetCell(ind)->position;
    }

    /**
     * @brief Convert a scan-grid linear index to its Cartesian voxel-center PCL point.
     * @param[in] ind Ind value in the representation given by `const int& ind`.
     * @return The result of `FARUtil::Point3DToPCLPoint(Ind2Point3D(ind))`.
     */
    inline PCLPoint Ind2PCLPoint(const int& ind) {
        return FARUtil::Point3DToPCLPoint(Ind2Point3D(ind));
    }

};


#endif