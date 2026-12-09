/**
 * @file graph_msger.h
 * @brief Graph msger interfaces, state and value helpers.
 */
#ifndef GRAPH_MSGER_H
#define GRAPH_MSGER_H

#include "utility.h"
#include "dynamic_graph.h"

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

/**
 * @brief Graph msger params state and value representation used by this component.
 */
struct GraphMsgerParams {
    GraphMsgerParams() = default;
    std::string frame_id;
    int   robot_id;
    int   votes_size;
    int   pool_size;
    float dist_margin;
};


/**
 * @brief Graph msger state and value representation used by this component.
 */
class GraphMsger {
public:
    GraphMsger() = default;
    ~GraphMsger() = default;

    /**
     * @brief Initialize configured component state and its middleware or geometry dependencies.
     * @param[in] nh ROS node handle used to create the component interfaces and load its
     *   parameters.
     * @param[in] params Params value in the representation given by `const GraphMsgerParams&
     *   params`.
     */
    void Init(const rclcpp::Node::SharedPtr nh, const GraphMsgerParams& params);

    /**
     * @brief Update global graph.
     * @param[in] graph Graph node used as graph in the connectivity or route calculation.
     */
    void UpdateGlobalGraph(const NodePtrStack& graph);

private:
    rclcpp::Node::SharedPtr nh_;
    GraphMsgerParams gm_params_;
    rclcpp::Publisher<visibility_graph_msg::msg::Graph>::SharedPtr  graph_pub_;
    rclcpp::Subscription<visibility_graph_msg::msg::Graph>::SharedPtr graph_sub_;

    NodePtrStack   global_graph_;
    PointCloudPtr  nodes_cloud_ptr_;
    PointKdTreePtr kdtree_graph_cloud_;

    /**
     * @brief Create decoded nav node.
     * @param[in] vnode Vnode exposing `position`, `is_covered`, `is_frontier`, `is_navpoint`,
     *   `is_boundary`.
     * @param[in,out] node_ptr Node ptr exposing `is_active`, `is_covered`, `is_frontier`,
     *   `is_finalized`, `pos_filter_vec`.
     */
    void CreateDecodedNavNode(const visibility_graph_msg::msg::Node& vnode, NavNodePtr& node_ptr);

    /**
     * @brief Check whether encode type holds for the supplied state.
     * @param[in] node_ptr Node ptr exposing `is_odom`, `is_finalized`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline bool IsEncodeType(const NavNodePtr& node_ptr) {
        if (node_ptr->is_odom || !node_ptr->is_finalized || FARUtil::IsOutsideGoal(node_ptr)) {
            return false;
        }
        return true;
    }

    /**
     * @brief Check whether mismatch free node holds for the supplied state.
     * @param[in] nearest_ptr Nearest ptr exposing `is_navpoint`, `is_boundary`.
     * @param[in] vnode Vnode exposing `is_navpoint`, `is_boundary`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline bool IsMismatchFreeNode(const NavNodePtr& nearest_ptr, const visibility_graph_msg::msg::Node& vnode) {
        if (nearest_ptr == NULL) return false;
        const bool is_navpoint = vnode.is_navpoint == 0 ? false : true;
        const bool is_boundary = vnode.is_boundary == 0 ? false : true;
        if (nearest_ptr->is_navpoint != is_navpoint || nearest_ptr->is_boundary != is_boundary) return true;
        return false;
    }
    

    /**
     * @brief Resolve a graph node ID through the supplied index map and node storage.
     * @param[in] node_id Node id value in the representation given by `const std::size_t& node_id`.
     * @param[in] idx_map Idx map exposing `find`.
     * @param[in] node_stack Graph node used as node stack in the connectivity or route calculation.
     * @return The `NavNodePtr` result computed from the accepted input values.
     */
    inline NavNodePtr IdToNodePtr(const std::size_t& node_id, const IdxMap& idx_map, const NodePtrStack& node_stack) {
        const auto it = idx_map.find(node_id);
        if (it != idx_map.end()) {
            const std::size_t idx = it->second;
            if (idx < node_stack.size()) {
                return node_stack[idx];
            }
        }
        return NULL;
    }

    /**
     * @brief Find an eligible navigation node within the supplied spatial radius.
     * @param[in] p P geometry in the coordinate system of the other supplied geometry values.
     * @param[in] radius Radius value in the representation given by `const float radius`.
     * @return The `NavNodePtr` result computed from the accepted input values.
     */
    NavNodePtr NearestNodePtrOnGraph(const Point3D p, const float radius);

    /**
     * @brief Encode graph.
     * @param[in] graphIn Graph node used as graph in in the connectivity or route calculation.
     * @param[in,out] graphOut Graph out exposing `nodes`, `header`.
     */
    void EncodeGraph(const NodePtrStack& graphIn, visibility_graph_msg::msg::Graph& graphOut);

    /**
     * @brief Handle incoming graph data and update the component state used by its processing loop.
     * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
     *   callback.
     */
    void GraphCallBack(const visibility_graph_msg::msg::Graph::SharedPtr msg);

    /**
     * @brief Publish global graph.
     * @param[in] graphIn Graph node used as graph in in the connectivity or route calculation.
     */
    void PublishGlobalGraph(const NodePtrStack& graphIn);

    /**
     * @brief Extract connect idxs.
     * @param[in] node ROS node or graph node addressed by this operation; the declared type
     *   determines which.
     * @param[in,out] connect_idxs Connect idxs value in the representation given by `IdxStack&
     *   connect_idxs`.
     * @param[in,out] poly_idxs Poly idxs value in the representation given by `IdxStack&
     *   poly_idxs`.
     * @param[in,out] contour_idxs Contour idxs value in the representation given by `IdxStack&
     *   contour_idxs`.
     * @param[in,out] traj_idxs Traj idxs value in the representation given by `IdxStack&
     *   traj_idxs`.
     */
    void ExtractConnectIdxs(const visibility_graph_msg::msg::Node& node,
                            IdxStack& connect_idxs,
                            IdxStack& poly_idxs,
                            IdxStack& contour_idxs,
                            IdxStack& traj_idxs);

};

#endif
