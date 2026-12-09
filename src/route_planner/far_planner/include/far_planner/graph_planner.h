/**
 * @file graph_planner.h
 * @brief Graph planner interfaces, state and value helpers.
 */
#ifndef GRAPH_PLANNER_H
#define GRAPH_PLANNER_H

#include "utility.h"
#include "dynamic_graph.h"
#include "contour_graph.h"
#include "path_validation.h"
#include "goal_arrival.h"

/**
 * @brief Reach vote states and diagnostic values.
 */
enum ReachVote {
    BLOCK = 0,
    REACH = 1
};

/**
 * @brief Graph planner params state and value representation used by this component.
 */
struct GraphPlannerParams {
    GraphPlannerParams() = default;
    float converge_dist;
    float adjust_radius;
    float momentum_dist;
    bool  is_autoswitch;
    int   free_thred;
    int   votes_size;
    int   momentum_thred;
};


/**
 * @brief Graph-search state and ordered route reconstruction for the original navigation task.
 */
class GraphPlanner {
private:
rclcpp::Node::SharedPtr nh_;
rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr attemptable_sub_;
GraphPlannerParams gp_params_;
NavNodePtr odom_node_ptr_  = NULL;

// goal related values
NavNodePtr goal_node_ptr_   = NULL;
Point3D origin_goal_pos_    = Point3D(0,0,0);
bool is_use_internav_goal_  = false;
bool command_is_free_nav_   = false;
bool is_goal_in_freespace_  = false;
bool is_terrain_associated_ = false;
bool is_goal_init_;
NodePtrStack current_graph_;
bool is_free_nav_goal_;
FARPathValidation::Status last_path_status_ = FARPathValidation::Status::NO_VALID_PATH;

// momentum planning values
NodePtrStack recorded_path_;
Point3D next_waypoint_;
int path_momentum_counter_;
bool is_global_path_init_;
float last_waypoint_dist_;
Point3D last_planning_odom_;

// local terrain map for freespace adjustment
Point3D grid_center_ = Point3D(0,0,0);
std::unique_ptr<grid_ns::Grid<char>> free_terrain_grid_;

/**
 * @brief Compute the queue priority used when expanding the supplied graph node.
 * @param[in] node_ptr Graph node used as node ptr in the connectivity or route calculation.
 * @return The `float` result computed from the accepted input values.
 */
float PriorityScore(const NavNodePtr& node_ptr);

/**
 * @brief Follow parent links to reconstruct an ordered route to the selected goal.
 * @param[in] goal_node_ptr Graph node used as goal node ptr in the connectivity or route
 *   calculation.
 * @param[in] is_free_nav Whether is free nav is selected for this operation.
 * @param[in,out] global_path Global path exposing `assign`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool ReconstructPath(const NavNodePtr& goal_node_ptr,
                     const bool& is_free_nav,
                     NodePtrStack& global_path);

/**
 * @brief Check whether node connect in free holds for the supplied state.
 * @param[in] current_node Graph node used as current node in the connectivity or route calculation.
 * @param[in] neighbor_node Graph node used as neighbor node in the connectivity or route
 *   calculation.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool IsNodeConnectInFree(const NavNodePtr& current_node,
                         const NavNodePtr& neighbor_node);

/**
 * @brief Check whether valid connect to goal holds for the supplied state.
 * @param[in] node_ptr Node ptr exposing `is_traversable`, `is_block_to_goal`, `position`.
 * @param[in] goal_node_ptr Goal node ptr exposing `position`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool IsValidConnectToGoal(const NavNodePtr& node_ptr, 
                          const NavNodePtr& goal_node_ptr);

/**
 * @brief Select the next actionable waypoint from the validated global route.
 * @param[in] global_path Graph node used as global path in the connectivity or route calculation.
 * @param[in] goal_ptr Unused by this implementation; retained by the declared interface.
 * @return The `NavNodePtr` result computed from the accepted input values.
 */
NavNodePtr NextNavWaypointFromPath(const NodePtrStack& global_path, const NavNodePtr goal_ptr);

/**
 * @brief Handle incoming attempt status data and update the component state used by its processing
 *   loop.
 * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
 *   callback.
 */
void AttemptStatusCallBack(const std_msgs::msg::Bool::SharedPtr msg);

/**
 * @brief Check whether invalid boundary holds for the supplied state.
 * @param[in] node_ptr1 Node ptr1 exposing `is_boundary`, `invalid_boundary`.
 * @param[in] node_ptr2 Node ptr2 exposing `is_boundary`, `id`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
inline bool IsInvalidBoundary(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
    if (node_ptr1->is_boundary && node_ptr2->is_boundary) {
        if (node_ptr1->invalid_boundary.find(node_ptr2->id) != node_ptr1->invalid_boundary.end()) {
            return true;
        }
    }
    return false;
}

/**
 * @brief Reset free terrain grid origin.
 * @param[in] p P exposing `x`, `y`, `z`.
 */
inline void ResetFreeTerrainGridOrigin(const Point3D& p) {
    Eigen::Vector3d grid_origin;
    grid_origin.x() = p.x - (free_terrain_grid_->GetResolution().x() * free_terrain_grid_->GetSize().x()) / 2.0f;
    grid_origin.y() = p.y - (free_terrain_grid_->GetResolution().y() * free_terrain_grid_->GetSize().y()) / 2.0f;
    grid_origin.z() = p.z - (free_terrain_grid_->GetResolution().z() * free_terrain_grid_->GetSize().z()) / 2.0f;
    free_terrain_grid_->SetOrigin(grid_origin);
    grid_center_ = p;
}

/* define inline functions */
/**
 * @brief /* define inline functions.
 * @param[in] graph Graph node used as graph in the connectivity or route calculation.
 */
inline void InitNodesStates(const NodePtrStack& graph) {
    for (const auto& node_ptr : graph) {
        node_ptr->gscore              = FARUtil::kINF;
        node_ptr->fgscore             = FARUtil::kINF;
        node_ptr->is_traversable      = false;
        node_ptr->is_free_traversable = false;
        node_ptr->parent              = NULL;
        node_ptr->free_parent         = NULL;
    }
}

/**
 * @brief Record path info.
 * @param[in] global_path Graph node used as global path in the connectivity or route calculation.
 */
inline void RecordPathInfo(const NodePtrStack& global_path) {
    if (global_path.size() < 2) {
        if (FARUtil::IsDebug) RCLCPP_ERROR(nh_->get_logger(), "GP: recording path for momontum fails, planning path is empty");
        return;
    }
    recorded_path_         = global_path;
    next_waypoint_         = global_path[1]->position;
    last_waypoint_dist_    = (odom_node_ptr_->position - next_waypoint_).norm();
    is_global_path_init_   = true;
    path_momentum_counter_ = 0;
    last_planning_odom_    = odom_node_ptr_->position;
}

/**
 * @brief Check whether reset block status holds for the supplied state.
 * @param[in] node_ptr Node ptr exposing `is_odom`, `is_near_nodes`, `is_finalized`, `is_frontier`,
 *   `edge_votes`.
 * @param[in] goal_ptr Goal ptr exposing `id`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
inline bool IsResetBlockStatus(const NavNodePtr& node_ptr, const NavNodePtr& goal_ptr) {
    if (node_ptr->is_odom || (node_ptr->is_near_nodes && (!node_ptr->is_finalized || node_ptr->is_frontier))) return true;
    if (!FARUtil::IsStaticEnv && node_ptr->is_near_nodes) return true;
    const auto it = node_ptr->edge_votes.find(goal_ptr->id);
    if (node_ptr->is_near_nodes && it != node_ptr->edge_votes.end() && int(it->second.size()) < gp_params_.votes_size) {
        return true;
    }
    return false;
}

/**
 * @brief Compute Euclidean distance between the two supplied graph-node positions.
 * @param[in] current_node Current node exposing `position`.
 * @param[in] neighbor_node Neighbor node exposing `position`.
 * @return The result of `(current_node->position - neighbor_node->position).norm()`.
 */
inline float EulerCost(const NavNodePtr& current_node,
                       const NavNodePtr& neighbor_node) 
{
    return (current_node->position - neighbor_node->position).norm();
}

/**
 * @brief Clear the current graph-search goal state.
 */
inline void GoalReset() {
    origin_goal_pos_ = Point3D(0,0,0);
    is_goal_in_freespace_ = false;
    if (goal_node_ptr_ != NULL) {
        if (!is_use_internav_goal_) DynamicGraph::ClearGoalNodeInGraph(goal_node_ptr_);
        else goal_node_ptr_->is_goal = false;
    }
    goal_node_ptr_ = NULL;
}

public:

GraphPlanner() = default;
~GraphPlanner() = default;

/**
 * @brief Initialize configured component state and its middleware or geometry dependencies.
 * @param[in] nh ROS node handle used to create the component interfaces and load its parameters.
 * @param[in] params Params value in the representation given by `const GraphPlannerParams& params`.
 */
void Init(const rclcpp::Node::SharedPtr nh, const GraphPlannerParams& params);


/**
 * Update Global Graph
 * @param vgraph current graph
*/
/**
 * @brief Update Global Graph.
 * @param[in] vgraph Graph node used as vgraph in the connectivity or route calculation.
 */
inline void UpdaetVGraph(const NodePtrStack& vgraph) {current_graph_ = vgraph;};

/**
 * Update Global Graph Traversability Status and gscores
 * @param graph current graph
 * @param odom_node_ptr current odom node ptr
 * @param goal_ptr current goal node ptr
*/
/**
 * @brief Update Global Graph Traversability Status and gscores.
 * @param[in] odom_node_ptr Graph node used as odom node ptr in the connectivity or route
 *   calculation.
 * @param[in] goal_ptr Graph node used as goal ptr in the connectivity or route calculation.
 */
void UpdateGraphTraverability(const NavNodePtr& odom_node_ptr, const NavNodePtr& goal_ptr);

/**
 * Generate path to goal based on traversibility result
 * @param goal_ptr current goal node
 * @param global_path(return) return the global path from odom node position
 * @param arrival classification from the current vehicle XY pose (not the graph node)
 * @param _nav_node_ptr(return) current navigation waypoint
 * @param _goal_p(return) goal position after free space adjust 
 * @param _is_fail(return) whether the planner fails to find the path
 * @param _is_succeed(return) whether the vehicle has reached the goal
 * @param _is_free_nav(return) the attemptable navigation status (True)->Non-attempts
 * @return whether or not planning success -> publish a valid path for navigation
*/

/**
 * @brief Generate path to goal based on traversibility result.
 * @param[in] goal_ptr Goal ptr exposing `position`, `is_free_traversable`.
 * @param[in] arrival Arrival value checked against `FARGoalArrival`.
 * @param[in,out] global_path Global path exposing `assign`.
 * @param[in,out] _nav_node_ptr Graph node used as nav node ptr in the connectivity or route
 *   calculation.
 * @param[in,out] _goal_p Goal p geometry in the coordinate system of the other supplied geometry
 *   values.
 * @param[in,out] _is_fails Whether is fails is selected for this operation.
 * @param[in,out] _is_succeed Whether is succeed is selected for this operation.
 * @param[in,out] _is_free_nav Whether is free nav is selected for this operation.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool PathToGoal(const NavNodePtr& goal_ptr,
                FARGoalArrival::State arrival,
                NodePtrStack& global_path,
                NavNodePtr&   _nav_node_ptr,
                Point3D&      _goal_p,
                bool&         _is_fails,
                bool&         _is_succeed,
                bool&         _is_free_nav);

/**
 * @brief Update connectivity between goal node and navigation graph
 * @param goal_ptr new create goal node pointer
 * @param updated_graph current updated navigation graph
 */

void UpdateGoalNavNodeConnects(const NavNodePtr& goal_ptr);

/**
 * Graph planner goal update API
 * @param goal goal position
*/
/**
 * @brief Graph planner goal update API.
 * @param[in] goal Goal geometry in the coordinate system of the other supplied geometry values.
 */
void UpdateGoal(const Point3D& goal);

// Remove only the active goal and path-memory state.  In particular this does
// not clear current_graph_, the visibility graph, or any terrain data.
/**
 * @brief Remove only the active goal and path-memory state.
 *
 * @details Remove only the active goal and path-memory state.  In particular this does not clear
 *   current_graph_, the visibility graph, or any terrain data.
 */
inline void CancelGoal() {
    GoalReset();
    is_goal_init_ = false;
    is_use_internav_goal_ = false;
    is_global_path_init_ = false;
    is_free_nav_goal_ = false;
    is_terrain_associated_ = false;
    recorded_path_.clear();
    next_waypoint_ = Point3D(0,0,0);
    last_waypoint_dist_ = 0.0f;
    last_planning_odom_ = Point3D(0,0,0);
    path_momentum_counter_ = 0;
}


/**
 * @brief Update free terrian grid for re-selecting goal position into free space
 * @param center current center of grid
 * @param obsCloudIn Obstalce point cloud input
 * @param freeCloudIn Free point cloud input
 */
void UpdateFreeTerrainGrid(const Point3D& center,
                           const PointCloudPtr& obsCloudIn, 
                           const PointCloudPtr& freeCloudIn);

/**
 * @brief Adjust goal position based on terrain and polygons
 * @param goal_ptr current goal node pointer
 * @param is_adjust_height whether or not adjust height of goal -> (False if multi layer planning)
 * @param[in] start_ptr Start ptr exposing `position`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
// The current start must be explicit: a goal can precede the first
// UpdateGraphTraverability call that populates odom_node_ptr_.
bool ReEvaluateGoalPosition(const NavNodePtr& goal_ptr, const NavNodePtr& start_ptr,
                            const bool& is_adjust_height);

/**
 * @brief Reset internal values and containers
 */
inline void ResetPlannerInternalValues() {
    goal_node_ptr_ = NULL; 
    odom_node_ptr_ = NULL;
    
    is_goal_init_         = false;
    is_use_internav_goal_ = false;
    is_global_path_init_  = false;
    is_free_nav_goal_     = false;
    is_goal_in_freespace_ = false;
    
    current_graph_.clear(); 
    recorded_path_.clear();
    path_momentum_counter_ = 0;
    last_waypoint_dist_    = 0.0;
    origin_goal_pos_    = Point3D(0,0,0);
    next_waypoint_      = Point3D(0,0,0);
    last_planning_odom_ = Point3D(0,0,0);
}

/**
 * @brief Read get goal node ptr from the current stored state.
 * @return Current `goal_node_ptr_` value.
 */
const NavNodePtr& GetGoalNodePtr() const { return goal_node_ptr_;};
/**
 * @brief Read goal correction reason from the current stored state.
 * @return Current `correction_reason_` value.
 */
const std::string& GoalCorrectionReason() const { return correction_reason_; }
std::string correction_reason_ = "NOT_EVALUATED";
/**
 * @brief Read is goal in freespace from the current stored state.
 * @return Current `is_goal_in_freespace_` value.
 */
bool IsGoalInFreespace() const { return is_goal_in_freespace_; }
/**
 * @brief Read is terrain associated from the current stored state.
 * @return Current `is_terrain_associated_` value.
 */
bool IsTerrainAssociated() const { return is_terrain_associated_; }
/**
 * @brief Read is free navigation goal from the current stored state.
 * @return Current `is_free_nav_goal_` value.
 */
bool IsFreeNavigationGoal() const { return is_free_nav_goal_; }
/**
 * @brief Read get odom node ptr from the current stored state.
 * @return Current `odom_node_ptr_` value.
 */
const NavNodePtr& GetOdomNodePtr() const { return odom_node_ptr_; }
/**
 * @brief Read get last path status from the current stored state.
 * @return Current `last_path_status_` value.
 */
const FARPathValidation::Status& GetLastPathStatus() const { return last_path_status_; }

/**
 * @brief Read the current origin node pos.
 * @param[in] is_adjusted_z Whether is adjusted z is selected for this operation.
 * @return The `Point3D` result computed from the accepted input values.
 */
Point3D GetOriginNodePos(const bool& is_adjusted_z) const {
    if (goal_node_ptr_ == NULL) return Point3D(0,0,0);
    if (!is_adjusted_z) return origin_goal_pos_;
    else {
        return Point3D(origin_goal_pos_.x,
                       origin_goal_pos_.y,
                       goal_node_ptr_->position.z);
    }
}

};

#endif
