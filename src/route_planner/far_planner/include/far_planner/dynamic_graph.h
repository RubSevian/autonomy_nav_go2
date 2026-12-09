/**
 * @file dynamic_graph.h
 * @brief Dynamic graph interfaces, state and value helpers.
 */
#ifndef DYNAMIC_GRAPH_H
#define DYNAMIC_GRAPH_H

#include "utility.h"
#include "contour_graph.h"
#include "terrain_planner.h"
#include "map_handler.h"


/**
 * @brief Dynamic graph params state and value representation used by this component.
 */
struct DynamicGraphParams {
    DynamicGraphParams() = default;
    int   dumper_thred;
    int   finalize_thred;
    int   pool_size;
    int   votes_size;
    float kConnectAngleThred;
    float filter_pos_margin;
    float filter_dirs_margin;
    float frontier_perimeter_thred;
};

/**
 * @brief Maintained navigation-node graph updated from local contour and terrain evidence.
 */
class DynamicGraph {  
private:
    rclcpp::Node::SharedPtr nh_;
    Point3D robot_pos_;
    NavNodePtr odom_node_ptr_     = NULL;
    NavNodePtr cur_internav_ptr_  = NULL;
    NavNodePtr last_internav_ptr_ = NULL;
    NodePtrStack new_nodes_;
    NodePtrStack near_nav_nodes_, wide_near_nodes_, extend_match_nodes_, margin_near_nodes_;
    NodePtrStack internav_near_nodes_, surround_internav_nodes_;
    NodePtrStack out_contour_nodes_;
    float CONNECT_ANGLE_COS, NOISE_ANGLE_COS;
    bool is_bridge_internav_ = false;
    Point3D last_connect_pos_;

    static DynamicGraphParams dg_params_;
    static std::size_t id_tracker_; // Global unique id start from "0" [per robot]
    static NodePtrStack globalGraphNodes_;
    static std::unordered_map<std::size_t, NavNodePtr> idx_node_map_;
    static std::unordered_map<NavNodePtr, std::pair<int, std::unordered_set<NavNodePtr>>> out_contour_nodes_map_;

    TerrainPlanner terrain_planner_;
    TerrainPlannerParams tp_params_;

    /* Evaluate exist edges */
    /**
     * @brief /* Evaluate exist edges.
     * @param[in] node_ptr1 Node ptr1 exposing `position`, `is_odom`, `is_navpoint`,
     *   `is_contour_match`, `edge_votes`.
     * @param[in] node_ptr2 Node ptr2 exposing `position`, `is_odom`, `is_navpoint`,
     *   `is_contour_match`, `id`.
     * @param[in] is_check_contour Whether is check contour is selected for this operation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsValidConnect(const NavNodePtr& node_ptr1, 
                        const NavNodePtr& node_ptr2,
                        const bool& is_check_contour);

    /**
     * @brief Re-evaluate a navigation node using the current local contour evidence.
     * @param[in] node_ptr Graph node used as node ptr in the connectivity or route calculation.
     * @param _is_wall_end Whether is wall end is selected for this operation.
     * @param[in] is_nearby_update Whether is nearby update is selected for this operation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool NodeLocalPerception(const NavNodePtr& node_ptr,
                             bool& _is_wall_end,
                             const bool& is_nearby_update = true);

    /**
     * @brief Check whether in direct constraint holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `is_odom`, `is_frontier`, `free_direct`, `position`,
     *   `surf_dirs`.
     * @param[in] node_ptr2 Node ptr2 exposing `is_frontier`, `is_odom`, `position`, `free_direct`,
     *   `surf_dirs`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsInDirectConstraint(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2);

    /**
     * @brief Check whether in contour dir constraint holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `is_finalized`, `free_direct`, `position`,
     *   `surf_dirs`, `contour_connects`.
     * @param[in] node_ptr2 Node ptr2 exposing `position`, `is_finalized`, `free_direct`,
     *   `surf_dirs`, `contour_connects`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsInContourDirConstraint(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2);

    /**
     * @brief Check whether inter navpoint necessary holds for the supplied state.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsInterNavpointNecessary();

    /**
     * @brief Check whether frontier node holds for the supplied state.
     * @param[in] node_ptr Node ptr exposing `is_contour_match`, `is_block_frontier`, `is_covered`,
     *   `free_direct`, `ctnode`.
     * @return Current `is_frontier` value.
     */
    bool IsFrontierNode(const NavNodePtr& node_ptr);

    /**
     * @brief Re-evaluate convexity.
     * @param[in] node_ptr Node ptr exposing `is_contour_match`, `ctnode`, `surf_dirs`,
     *   `free_direct`.
     */
    void ReEvaluateConvexity(const NavNodePtr& node_ptr);

    /* Merge two nodes in Graph into one remain node, (mark one node as merged)*/
    /**
     * @brief /* Merge two nodes in Graph into one remain node, (mark one node as merged).
     * @param[in] node_ptr1 Graph node used as node ptr1 in the connectivity or route calculation.
     * @param[in] node_ptr2 Graph node used as node ptr2 in the connectivity or route calculation.
     */
    void MergeNodeInGraph(const NavNodePtr& node_ptr1, 
                          const NavNodePtr& node_ptr2);

    /* check whether there is a connection in similar diection */
    /**
     * @brief /* check whether there is a connection in similar diection.
     * @param[in] node_ptr_from Node ptr from exposing `is_odom`, `contour_connects`.
     * @param[in] node_ptr_to Node ptr to exposing `is_odom`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsSimilarConnectInDiection(const NavNodePtr& node_ptr_from,
                                    const NavNodePtr& node_ptr_to);

    /**
     * @brief Check whether activate nav node holds for the supplied state.
     * @param[in] node_ptr Node ptr exposing `is_active`, `position`, `connect_nodes`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsActivateNavNode(const NavNodePtr& node_ptr);

    /**
     * @brief Check whether a shorter connect in dir holds for the supplied state.
     * @param[in] node_ptr_from Node ptr from exposing `is_navpoint`, `is_covered`, `connect_nodes`,
     *   `position`, `contour_connects`.
     * @param[in] node_ptr_to Node ptr to exposing `is_navpoint`, `is_covered`, `position`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsAShorterConnectInDir(const NavNodePtr& node_ptr_from, const NavNodePtr& node_ptr_to);

    /**
     * @brief Update node position.
     * @param[in] node_ptr Node ptr exposing `is_finalized`, `pos_filter_vec`, `position`.
     * @param[in] new_pos New pos geometry in the coordinate system of the other supplied geometry
     *   values.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool UpdateNodePosition(const NavNodePtr& node_ptr, const Point3D& new_pos);

    /**
     * @brief Initialize node position.
     * @param[in] node_ptr Node ptr exposing `pos_filter_vec`, `position`.
     * @param[in] new_pos New pos geometry in the coordinate system of the other supplied geometry
     *   values.
     */
    static void InitNodePosition(const NavNodePtr& node_ptr, const Point3D& new_pos); 

    /**
     * @brief Update node surf dirs.
     * @param[in] node_ptr Node ptr exposing `surf_dirs`, `free_direct`, `is_finalized`,
     *   `surf_dirs_vec`.
     * @param[in] cur_dirs Cur dirs geometry in the coordinate system of the other supplied geometry
     *   values.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool UpdateNodeSurfDirs(const NavNodePtr& node_ptr, PointPair cur_dirs);

    /**
     * @brief Rebuild graph adjacency after the current node and contour updates.
     */
    void ReOrganizeGraphConnect();

    /**
     * @brief Re-evaluate corner.
     * @param[in] node_ptr Node ptr exposing `is_boundary`, `is_navpoint`, `position`,
     *   `is_contour_match`, `is_finalized`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool ReEvaluateCorner(const NavNodePtr node_ptr);

    /**
     * @brief Record contour vote.
     * @param[in] node_ptr1 Node ptr1 exposing `contour_votes`, `id`, `potential_contours`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `contour_votes`, `potential_contours`.
     */
    void RecordContourVote(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2);

    /**
     * @brief Delete contour vote.
     * @param[in] node_ptr1 Node ptr1 exposing `contour_votes`, `id`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `contour_votes`.
     */
    void DeleteContourVote(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2);

    /**
     * @brief Retain the selected contour connections for the supplied navigation node.
     * @param[in] node_ptr Node ptr exposing `contour_votes`, `potential_contours`, `poly_connects`.
     */
    void TopTwoContourConnector(const NavNodePtr& node_ptr);

    /**
     * @brief Check whether node fully covered holds for the supplied state.
     * @param[in] node_ptr Node ptr exposing `is_covered`, `position`, `free_direct`, `id`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsNodeFullyCovered(const NavNodePtr& node_ptr);

    /**
     * @brief Re-evaluate connect using terrian.
     * @param[in] node_ptr1 Graph node used as node ptr1 in the connectivity or route calculation.
     * @param[in] node_ptr2 Graph node used as node ptr2 in the connectivity or route calculation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool ReEvaluateConnectUsingTerrian(const NavNodePtr& node_ptr1, const NavNodePtr node_ptr2);


    /**
     * @brief Check whether node in terrain occupy holds for the supplied state.
     * @param[in] node_ptr Node ptr exposing `position`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline bool IsNodeInTerrainOccupy(const NavNodePtr& node_ptr) {
        if (!FARUtil::IsStaticEnv && terrain_planner_.IsPointOccupy(node_ptr->position)) return true;
        return false;
    }

    /* Defince inline functions*/

    /* Assign ID to new navigation node */
    /**
     * @brief /* Defince inline functions /* Assign ID to new navigation node.
     * @param[in] node_ptr Node ptr exposing `id`.
     */
    static inline void AssignGlobalNodeID(const NavNodePtr& node_ptr) {
        node_ptr->id = id_tracker_;
        idx_node_map_.insert({node_ptr->id, node_ptr});
        id_tracker_ ++;
    }

    /**
     * @brief Remove node id from map.
     * @param[in] node_ptr Node ptr exposing `id`.
     */
    static inline void RemoveNodeIdFromMap(const NavNodePtr& node_ptr) {
        idx_node_map_.erase(node_ptr->id);
    }

    /**
     * @brief Update cur inter nav node.
     * @param[in] internav_node_ptr Internav node ptr exposing `is_navpoint`.
     */
    inline void UpdateCurInterNavNode(const NavNodePtr& internav_node_ptr) {
        if (internav_node_ptr == NULL || !internav_node_ptr->is_navpoint) return;
        cur_internav_ptr_ = internav_node_ptr;
        if (last_internav_ptr_ == NULL) { // init inter navigation nodes
            terrain_planner_.UpdateCenterNode(cur_internav_ptr_);
            last_internav_ptr_ = cur_internav_ptr_;
        } else if (last_internav_ptr_ != cur_internav_ptr_) {
            terrain_planner_.UpdateCenterNode(cur_internav_ptr_);
            this->AddTrajectoryConnect(cur_internav_ptr_, last_internav_ptr_);
            last_internav_ptr_ = cur_internav_ptr_;
        } 
    }

    /**
     * @brief Add trajectory connect.
     * @param[in] cur_node Cur node exposing `trajectory_connects`, `trajectory_votes`, `id`.
     * @param[in] last_node Last node exposing `trajectory_connects`, `id`, `trajectory_votes`.
     */
    inline void AddTrajectoryConnect(const NavNodePtr& cur_node, const NavNodePtr& last_node) {
        if (last_node == NULL || cur_node == NULL) return;
        if (!FARUtil::IsTypeInStack(last_node, cur_node->trajectory_connects) &&
            !FARUtil::IsTypeInStack(cur_node, last_node->trajectory_connects)) 
        {
            cur_node->trajectory_votes.insert({last_node->id, 0});
            last_node->trajectory_votes.insert({cur_node->id, 0});
            cur_node->trajectory_connects.push_back(last_node);
            last_node->trajectory_connects.push_back(cur_node);
        }
    }

    /**
     * @brief Record valid traj edge.
     * @param[in] node_ptr1 Node ptr1 exposing `trajectory_votes`, `id`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `trajectory_votes`.
     */
    inline void RecordValidTrajEdge(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        const auto it1 = node_ptr1->trajectory_votes.find(node_ptr2->id);
        const auto it2 = node_ptr2->trajectory_votes.find(node_ptr1->id);
    
        if (it1->second > 0) {
            it1->second --, it2->second --;
        }
    }

    /**
     * @brief Remove in valid traj edge.
     * @param[in] node_ptr1 Node ptr1 exposing `trajectory_votes`, `id`, `trajectory_connects`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `trajectory_votes`, `trajectory_connects`.
     */
    inline void RemoveInValidTrajEdge(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        const auto it1 = node_ptr1->trajectory_votes.find(node_ptr2->id);
        const auto it2 = node_ptr2->trajectory_votes.find(node_ptr1->id);
        if (FARUtil::IsDebug) {
            if (it1 == node_ptr1->trajectory_votes.end() || it2 == node_ptr2->trajectory_votes.end() || it1->second != it2->second) {
                RCLCPP_ERROR(nh_->get_logger(), "DG: Trajectory votes queue error.");
                return;
            }
        }
        it1->second ++, it2->second ++;
        if (int(it1->second) > dg_params_.finalize_thred) { // clear trajectory connections and votes
            if (FARUtil::IsDebug) RCLCPP_ERROR(nh_->get_logger(), "DG: Current trajectory edge disconnected, no traversable path found.");
            node_ptr1->trajectory_votes.erase(node_ptr2->id);
            FARUtil::EraseNodeFromStack(node_ptr2, node_ptr1->trajectory_connects);

            node_ptr2->trajectory_votes.erase(node_ptr1->id);
            FARUtil::EraseNodeFromStack(node_ptr1, node_ptr2->trajectory_connects);

        }
    }

    /* Define inline functions */
    /**
     * @brief /* Define inline functions.
     * @param[in] node_ptr Node ptr exposing `clear_dumper_count`, `is_navpoint`, `is_merged`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline bool SetNodeToClear(const NavNodePtr& node_ptr) {
        if (FARUtil::IsStaticNode(node_ptr)) return false;
        node_ptr->clear_dumper_count ++;
        const int N = node_ptr->is_navpoint ? dg_params_.dumper_thred * 2 : dg_params_.dumper_thred;
        if (node_ptr->clear_dumper_count > N) {
            node_ptr->is_merged = true;
            return true;
        }
        return false;
    }

    /**
     * @brief Update near nodes with matched margin nodes.
     * @param[in] margin_nodes Graph node used as margin nodes in the connectivity or route
     *   calculation.
     * @param[in,out] near_nodes Graph node used as near nodes in the connectivity or route
     *   calculation.
     * @param[in,out] wide_nodes Graph node used as wide nodes in the connectivity or route
     *   calculation.
     */
    inline void UpdateNearNodesWithMatchedMarginNodes(const NodePtrStack& margin_nodes, NodePtrStack& near_nodes, NodePtrStack& wide_nodes) {
        for (const auto& node_ptr : margin_nodes) {
            if (node_ptr->is_contour_match) {
                node_ptr->is_wide_near = true, wide_nodes.push_back(node_ptr);
                node_ptr->is_near_nodes = true, near_nodes.push_back(node_ptr);
            }
        }
    }

    /**
     * @brief Reduce the node suppression counter after renewed supporting evidence.
     * @param[in] node_ptr Node ptr exposing `clear_dumper_count`.
     */
    inline void ReduceDumperCounter(const NavNodePtr& node_ptr) {
        if (FARUtil::IsStaticNode(node_ptr)) return;
        node_ptr->clear_dumper_count --;
        if (node_ptr->clear_dumper_count < 0) {
            node_ptr->clear_dumper_count = 0;
        }
    }

    /**
     * @brief Check whether internav in range holds for the supplied state.
     * @param[in] cur_inter_ptr Cur inter ptr exposing `fgscore`, `position`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline bool IsInternavInRange(const NavNodePtr& cur_inter_ptr) {
        if (cur_inter_ptr == NULL) return false;
        if (cur_inter_ptr->fgscore > FARUtil::kLocalPlanRange || 
            !FARUtil::IsPointInToleratedHeight(cur_inter_ptr->position, FARUtil::kMarginHeight)) 
        {
            return false;
        }
        return true;
    }

    /**
     * @brief Check whether poly matched for connect holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `is_finalized`, `is_contour_match`.
     * @param[in] node_ptr2 Node ptr2 exposing `is_finalized`, `is_contour_match`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline bool IsPolyMatchedForConnect(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        if ((node_ptr1->is_finalized && !node_ptr1->is_contour_match && !FARUtil::IsFreeNavNode(node_ptr1)) || 
            (node_ptr2->is_finalized && !node_ptr2->is_contour_match && !FARUtil::IsFreeNavNode(node_ptr2))) 
        {
            return false;
        }
        return true;
    }

    /**
     * @brief Check whether polygon edge vote true holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `edge_votes`, `id`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `edge_votes`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline bool IsPolygonEdgeVoteTrue(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        const auto it1 = node_ptr1->edge_votes.find(node_ptr2->id);
        const auto it2 = node_ptr2->edge_votes.find(node_ptr1->id);
        if (it1 != node_ptr1->edge_votes.end() && it2 != node_ptr2->edge_votes.end()) {
            if (FARUtil::IsVoteTrue(it1->second)) {
                if (FARUtil::IsDebug && !FARUtil::IsVoteTrue(it2->second)) RCLCPP_ERROR(nh_->get_logger(), "DG: Polygon edge vote result are not matched.");
                if (IsNodeDirectConnect(node_ptr1, node_ptr2) || it1->second.size() > 2) {
                    return true;
                }
            }
        }
        return false;
    }

    /**
     * @brief Check whether node direct connect holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `is_contour_match`.
     * @param[in] node_ptr2 Node ptr2 exposing `is_contour_match`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline bool IsNodeDirectConnect(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        if (FARUtil::IsFreeNavNode(node_ptr1) || FARUtil::IsFreeNavNode(node_ptr2)) return true;
        if (node_ptr1->is_contour_match || node_ptr2->is_contour_match) return true;
        return false;
    }

    /**
     * @brief Add node to outrange contour map.
     * @param[in] node_ptr Graph node used as node ptr in the connectivity or route calculation.
     */
    inline void AddNodeToOutrangeContourMap(const NavNodePtr& node_ptr) {
        const auto it = out_contour_nodes_map_.find(node_ptr);
        if (it != out_contour_nodes_map_.end()) it->second.first = dg_params_.finalize_thred;
        else {
            std::unordered_set<NavNodePtr> empty_set;
            const auto init_pair = std::make_pair(dg_params_.finalize_thred, empty_set);
            out_contour_nodes_map_.insert({node_ptr, init_pair});
        }   
    }

    /* Create new navigation node, and return a shared pointer to it */
    /**
     * @brief /* Create new navigation node, and return a shared pointer to it.
     * @param[in] ctnode_ptr Ctnode ptr exposing `position`, `free_direct`, `surf_dirs`.
     * @param[in,out] node_ptr Node ptr exposing `is_contour_match`, `ctnode`, `free_direct`.
     */
    inline void CreateNewNavNodeFromContour(const CTNodePtr& ctnode_ptr, NavNodePtr& node_ptr) {
        CreateNavNodeFromPoint(ctnode_ptr->position, node_ptr, false);
        node_ptr->is_contour_match = true;
        node_ptr->ctnode = ctnode_ptr;
        node_ptr->free_direct = ctnode_ptr->free_direct;
        UpdateNodeSurfDirs(node_ptr, ctnode_ptr->surf_dirs);
    }

    /**
     * @brief Check whether boundary connect holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `is_boundary`, `contour_connects`.
     * @param[in] node_ptr2 Node ptr2 exposing `is_boundary`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline bool IsBoundaryConnect(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        if (node_ptr1->is_boundary && node_ptr2->is_boundary) {
            if (FARUtil::IsTypeInStack(node_ptr2, node_ptr1->contour_connects)) {
                return true;
            }
        }
        return false;
    }

    /**
     * @brief Check whether a valid new node holds for the supplied state.
     * @param[in] ctnode_ptr Ctnode ptr exposing `position`, `is_contour_necessary`.
     * @param[in,out] is_near_new Whether is near new is selected for this operation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline bool IsAValidNewNode(const CTNodePtr ctnode_ptr, bool& is_near_new) {
        is_near_new = FARUtil::IsPointNearNewPoints(ctnode_ptr->position, true);
        if (ctnode_ptr->is_contour_necessary || is_near_new) {
            if (MapHandler::IsNavPointOnTerrainNeighbor(ctnode_ptr->position, false) && IsPointOnTerrain(ctnode_ptr->position)) {
                return true;
            } else if (ctnode_ptr->is_contour_necessary) {
                ctnode_ptr->is_contour_necessary = false;
            }
        }
        return false;
    }

    /**
     * @brief Add contour connect.
     * @param[in] node_ptr1 Node ptr1 exposing `contour_connects`.
     * @param[in] node_ptr2 Node ptr2 exposing `contour_connects`.
     */
    static inline void AddContourConnect(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        if (!FARUtil::IsTypeInStack(node_ptr1, node_ptr2->contour_connects) &&
            !FARUtil::IsTypeInStack(node_ptr2, node_ptr1->contour_connects))
        {
            node_ptr1->contour_connects.push_back(node_ptr2);
            node_ptr2->contour_connects.push_back(node_ptr1);
            ContourGraph::AddContourToSets(node_ptr1, node_ptr2);
        }
    }

    /**
     * @brief Delete contour connect.
     * @param[in] node_ptr1 Node ptr1 exposing `contour_connects`.
     * @param[in] node_ptr2 Node ptr2 exposing `contour_connects`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static inline bool DeleteContourConnect(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        if (!FARUtil::IsTypeInStack(node_ptr1, node_ptr2->contour_connects)) return false;
        
        FARUtil::EraseNodeFromStack(node_ptr2, node_ptr1->contour_connects);
        FARUtil::EraseNodeFromStack(node_ptr1, node_ptr2->contour_connects);
        ContourGraph::DeleteContourFromSets(node_ptr1, node_ptr2);
        return true;
    }

    /**
     * @brief Clear trajectory connect in graph.
     * @param[in] node_ptr Node ptr exposing `trajectory_connects`, `id`, `trajectory_votes`.
     */
    static inline void ClearTrajectoryConnectInGraph(const NavNodePtr& node_ptr) {
        for (const auto& tjnode_ptr : node_ptr->trajectory_connects) {
            tjnode_ptr->trajectory_votes.erase(node_ptr->id);
            FARUtil::EraseNodeFromStack(node_ptr, tjnode_ptr->trajectory_connects);
        }
        node_ptr->trajectory_connects.clear();
        node_ptr->trajectory_votes.clear();
    }

    /**
     * @brief Reset blocked contour pairs.
     * @param[in] node_ptr Node ptr exposing `contour_connects`.
     */
    static inline void ResetBlockedContourPairs(const NavNodePtr& node_ptr) {
        if (node_ptr->contour_connects.empty()) return;
        const std::size_t N = node_ptr->contour_connects.size();
        for (std::size_t i=0; i<N; i++) {
            for (std::size_t j=0; j<N; j++) {
                if (i == j || j > i) continue;
                const NavNodePtr cnode1 = node_ptr->contour_connects[i];
                const NavNodePtr cnode2 = node_ptr->contour_connects[j];
                const auto it1 = cnode1->contour_votes.find(cnode2->id);
                if (it1 != cnode1->contour_votes.end()) {
                    if (!FARUtil::IsVoteTrue(it1->second, false)) {
                        const auto it2 = cnode2->contour_votes.find(cnode1->id);
                        it1->second.clear(), it1->second.push_back(0);
                        it2->second.clear(), it2->second.push_back(0);
                    }
                }
            }
        }
    }

    /**
     * @brief Clear contour connection in graph.
     * @param[in] node_ptr Node ptr exposing `contour_connects`, `potential_contours`, `id`,
     *   `contour_votes`.
     */
    inline void ClearContourConnectionInGraph(const NavNodePtr& node_ptr) {
        // reset connected contour pairs if exists
        ResetBlockedContourPairs(node_ptr);
        for (const auto& ct_cnode_ptr : node_ptr->contour_connects) { 
            FARUtil::EraseNodeFromStack(node_ptr, ct_cnode_ptr->contour_connects);
            ContourGraph::DeleteContourFromSets(ct_cnode_ptr, node_ptr);
        }
        for (const auto& pt_cnode_ptr : node_ptr->potential_contours) {
            const auto it = pt_cnode_ptr->contour_votes.find(node_ptr->id);
            if (pt_cnode_ptr->is_active && !pt_cnode_ptr->is_near_nodes && FARUtil::IsVoteTrue(it->second, false)) {
                AddNodeToOutrangeContourMap(pt_cnode_ptr);
            }
            FARUtil::EraseNodeFromStack(node_ptr, pt_cnode_ptr->potential_contours);
            pt_cnode_ptr->contour_votes.erase(it);
        }
        node_ptr->contour_connects.clear();
        node_ptr->contour_votes.clear();
        node_ptr->potential_contours.clear();
    }

    /**
     * @brief Check whether merged node holds for the supplied state.
     * @param[in] node_ptr Node ptr exposing `is_merged`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static inline bool IsMergedNode(const NavNodePtr& node_ptr) {
        if (FARUtil::IsStaticNode(node_ptr)) {
            node_ptr->is_merged = false;
            return false;
        }
        if (node_ptr->is_merged) return true;
        return false;
    }

    /**
     * @brief Reset node filters.
     * @param[in] node_ptr Node ptr exposing `is_finalized`, `pos_filter_vec`, `surf_dirs_vec`.
     */
    inline void ResetNodeFilters(const NavNodePtr& node_ptr) {
        node_ptr->is_finalized = false;
        node_ptr->pos_filter_vec.clear();
        node_ptr->surf_dirs_vec.clear();
    }

    /**
     * @brief Reset contour votes.
     * @param[in] node_ptr Node ptr exposing `potential_contours`, `contour_votes`, `id`.
     */
    inline void ResetContourVotes(const NavNodePtr& node_ptr) {
        for (const auto& pcnode : node_ptr->potential_contours) {
            const auto it1 = node_ptr->contour_votes.find(pcnode->id);
            const auto it2 = pcnode->contour_votes.find(node_ptr->id);
            if (FARUtil::IsVoteTrue(it1->second, false)) {
                it1->second.clear(), it1->second.push_back(1);
                it2->second.clear(), it2->second.push_back(1);
            } else {
                it1->second.clear(), it1->second.push_back(0);
                it2->second.clear(), it2->second.push_back(0);
            }
        }
    }

    /**
     * @brief Reset polygon votes.
     * @param[in] node_ptr Node ptr exposing `potential_edges`, `edge_votes`, `id`.
     */
    inline void ResetPolygonVotes(const NavNodePtr& node_ptr) {
        for (const auto& pcnode : node_ptr->potential_edges) {
            const auto it1 = node_ptr->edge_votes.find(pcnode->id);
            const auto it2 = pcnode->edge_votes.find(node_ptr->id);
            if (FARUtil::IsVoteTrue(it1->second)) {
                it1->second.clear(), it1->second.push_back(1);
                it2->second.clear(), it2->second.push_back(1);
            } else {
                it1->second.clear(), it1->second.push_back(0);
                it2->second.clear(), it2->second.push_back(0);
            }
        }
    }

    /**
     * @brief Reset node connect votes.
     * @param[in] node_ptr Graph node used as node ptr in the connectivity or route calculation.
     */
    inline void ResetNodeConnectVotes(const NavNodePtr& node_ptr) {
        // reset contours
        ResetContourVotes(node_ptr);
        // reset polygon connections
        ResetPolygonVotes(node_ptr);
    }

    /**
     * @brief Clear node from internal stack.
     * @param[in] node_ptr Node ptr exposing `is_navpoint`.
     */
    inline void ClearNodeFromInternalStack(const NavNodePtr& node_ptr) {
        FARUtil::EraseNodeFromStack(node_ptr, near_nav_nodes_);
        FARUtil::EraseNodeFromStack(node_ptr, wide_near_nodes_);
        FARUtil::EraseNodeFromStack(node_ptr, margin_near_nodes_);
        if (node_ptr->is_navpoint) {
            FARUtil::EraseNodeFromStack(node_ptr, internav_near_nodes_);
            FARUtil::EraseNodeFromStack(node_ptr, surround_internav_nodes_);
        }
    }

    /* Clear nodes in global graph which is marked as merge */
    /**
     * @brief /* Clear nodes in global graph which is marked as merge.
     */
    inline void ClearMergedNodesInGraph() {
        // remove nodes
        for (auto it = globalGraphNodes_.begin(); it != globalGraphNodes_.end(); it ++) {
            if (IsMergedNode(*it)) {
                ClearNodeConnectInGraph(*it);
                ClearContourConnectionInGraph(*it);
                ClearTrajectoryConnectInGraph(*it);
                RemoveNodeIdFromMap(*it);
                ClearNodeFromInternalStack(*it);
                globalGraphNodes_.erase(it--);
            }
        }
        // clean outrange contour nodes 
        out_contour_nodes_.clear();
        for (auto it = out_contour_nodes_map_.begin(); it != out_contour_nodes_map_.end();) {
            it->second.first --;
            if (it->second.first <= 0 || it->first->is_near_nodes || IsMergedNode(it->first)) it = out_contour_nodes_map_.erase(it);
            else {
                out_contour_nodes_.push_back(it->first);
                ++ it;
            }
        }
    }

public:
    DynamicGraph() = default;
    ~DynamicGraph() = default;

    /**
     * @brief Initialize configured component state and its middleware or geometry dependencies.
     * @param[in] nh ROS node handle used to create the component interfaces and load its
     *   parameters.
     * @param[in] params Params value in the representation given by `const DynamicGraphParams&
     *   params`.
     */
    void Init(const rclcpp::Node::SharedPtr nh, const DynamicGraphParams& params);

    /**
     *  Updtae robot pos and odom node 
     *  @param robot_pos current robot position in world frame
    */
    /**
     * @brief Updtae robot pos and odom node.
     * @param[in] robot_pos Robot pos geometry in the coordinate system of the other supplied
     *   geometry values.
     */
    void UpdateRobotPosition(const Point3D& robot_pos);

    /**
     * Extract Navigation Nodes from Vertices Detected -> Update [new_nodes_] internally.
     * @param new_ctnodes new contour vertices without matching global navigation node
    */
    /**
     * @brief Extract Navigation Nodes from Vertices Detected -> Update [new_nodes_] internally.
     * @param[in] new_ctnodes Graph node used as new ctnodes in the connectivity or route
     *   calculation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool ExtractGraphNodes(const CTNodeStack& new_ctnodes);

    /**
     * Update Entire Navigation Graph with given new navigation nodes --
     * 1. clear false positive nodes detection
     * 2. Update Edges between exsiting nodes
     * 3. Adding edges between existing nodes with new extracted nodes
     * @param new_nodes new extracted navigation nodes given for graph updating
     * @param is_freeze_vgraph is stop visibility graph update (except for robot node)
     * @param clear_nodes existing nodes which is now recoginzed as false positive
    */
    /**
     * @brief Update Entire Navigation Graph with given new navigation nodes -- 1.
     *
     * @details Update Entire Navigation Graph with given new navigation nodes -- 1. clear false
     *   positive nodes detection 2. Update Edges between exsiting nodes 3. Adding edges between
     *   existing nodes with new extracted nodes
     * @param[in] new_nodes Graph node used as new nodes in the connectivity or route calculation.
     * @param[in] is_freeze_vgraph Whether is freeze vgraph is selected for this operation.
     * @param[in,out] clear_node Graph node used as clear node in the connectivity or route
     *   calculation.
     */
    void UpdateNavGraph(const NodePtrStack& new_nodes,
                        const bool& is_freeze_vgraph,
                        NodePtrStack& clear_node);


    /**
     *  Updtae local in range nods stack: near nodes, wide near nodes etc.,
    */
    /**
     * @brief Updtae local in range nods stack: near nodes, wide near nodes etc.,.
     */
    void UpdateGlobalNearNodes();

    /* Static Functions */

    /**
     * @brief /* Static Functions.
     * @param[in] node_ptr1 Node ptr1 exposing `edge_votes`, `id`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `edge_votes`.
     * @param[in] queue_size Queue size value in the representation given by `const int&
     *   queue_size`.
     * @param[in] is_reset Whether is reset is selected for this operation.
     */
    static void DeletePolygonVote(const NavNodePtr& node_ptr1, 
                                  const NavNodePtr& node_ptr2, 
                                  const int& queue_size,
                                  const bool& is_reset=false);

    /**
     * @brief Record polygon vote.
     * @param[in] node_ptr1 Node ptr1 exposing `edge_votes`, `id`, `potential_edges`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `edge_votes`, `potential_edges`.
     * @param[in] queue_size Queue size value in the representation given by `const int&
     *   queue_size`.
     * @param[in] is_reset Whether is reset is selected for this operation.
     */
    static void RecordPolygonVote(const NavNodePtr& node_ptr1, 
                                  const NavNodePtr& node_ptr2, 
                                  const int& queue_size,
                                  const bool& is_reset=false);

    /**
     * @brief Update polygon-edge connectivity evidence for the supplied node pair.
     * @param[in] node_ptr1 Node ptr1 exposing `edge_votes`, `id`, `potential_edges`,
     *   `poly_connects`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `edge_votes`, `potential_edges`,
     *   `poly_connects`.
     * @param[in] queue_size Queue size value in the representation given by `const int&
     *   queue_size`.
     */
    static void FillPolygonEdgeConnect(const NavNodePtr& node_ptr1,
                                       const NavNodePtr& node_ptr2,
                                       const int& queue_size);

    /**
     * @brief Update contour-connectivity evidence for the supplied node pair.
     * @param[in] node_ptr1 Node ptr1 exposing `contour_votes`, `id`, `potential_contours`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `contour_votes`, `potential_contours`.
     * @param[in] queue_size Queue size value in the representation given by `const int&
     *   queue_size`.
     */
    static void FillContourConnect(const NavNodePtr& node_ptr1,
                                   const NavNodePtr& node_ptr2,
                                   const int& queue_size);

    /**
     * @brief Connect the supplied trajectory nodes in the maintained navigation graph.
     * @param[in] node_ptr1 Node ptr1 exposing `trajectory_votes`, `id`, `trajectory_connects`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `trajectory_votes`, `trajectory_connects`.
     */
    static void FillTrajConnect(const NavNodePtr& node_ptr1,
                                const NavNodePtr& node_ptr2);

    /**
     * @brief Check whether on terrain connect holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `is_active`, `position`, `contour_votes`,
     *   `is_frontier`, `terrain_votes`.
     * @param[in] node_ptr2 Node ptr2 exposing `is_active`, `position`, `id`, `is_frontier`.
     * @param[in] is_contour Whether is contour is selected for this operation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsOnTerrainConnect(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2, const bool& is_contour);

    /**
     * @brief Update the retained votes used to classify a node as a frontier.
     * @param[in] node_ptr Node ptr exposing `frontier_votes`.
     * @param[in] is_frontier Whether is frontier is selected for this operation.
     */
    static inline void FillFrontierVotes(const NavNodePtr& node_ptr, const bool& is_frontier) {
        if (is_frontier) {
            std::deque<int> vote_queue(dg_params_.finalize_thred, 1);
            node_ptr->frontier_votes = vote_queue;
        }
    } 

    /**
     * @brief Check whether point on terrain holds for the supplied state.
     * @param[in] p P exposing `z`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static inline bool IsPointOnTerrain(const Point3D& p) {
        bool UNUSE_match = false;
        const float terrain_h = MapHandler::TerrainHeightOfPoint(p, UNUSE_match, true);
        if (abs(p.z - terrain_h - FARUtil::vehicle_height) < FARUtil::kTolerZ) {
            return true;
        }
        return false;
    }

    /**
     * @brief Check whether convex connect holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `free_direct`.
     * @param[in] node_ptr2 Node ptr2 exposing `free_direct`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static inline bool IsConvexConnect(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        if (node_ptr1->free_direct != NodeFreeDirect::CONCAVE && node_ptr2->free_direct != NodeFreeDirect::CONCAVE) {
            return true;
        }
        return false;
    }

    /**
     * @brief Remove invaild terrain connect.
     * @param[in] node_ptr1 Node ptr1 exposing `terrain_votes`, `id`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `terrain_votes`.
     */
    static inline void RemoveInvaildTerrainConnect(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        const auto it1 = node_ptr1->terrain_votes.find(node_ptr2->id);
        if (it1 == node_ptr1->terrain_votes.end()) {
            node_ptr1->terrain_votes.insert({node_ptr2->id, 1});
            node_ptr2->terrain_votes.insert({node_ptr1->id, 1});
        } else if (int(it1->second) < dg_params_.finalize_thred * 2) {
            const auto it2 = node_ptr2->terrain_votes.find(node_ptr1->id);
            it1->second ++, it2->second ++;
        }
    }

    /**
     * @brief Record vaild terrain connect.
     * @param[in] node_ptr1 Node ptr1 exposing `terrain_votes`, `id`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `terrain_votes`.
     */
    static inline void RecordVaildTerrainConnect(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        const auto it1 = node_ptr1->terrain_votes.find(node_ptr2->id);
        if (it1 == node_ptr1->terrain_votes.end()) return;
        if (it1->second > 0) {
            const auto it2 = node_ptr2->terrain_votes.find(node_ptr1->id);
            it1->second --, it2->second --;
        }
    }

    /**
     * @brief Create nav node from point.
     * @param[in] point Point geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in,out] node_ptr Node ptr exposing `pos_filter_vec`, `surf_dirs_vec`, `ctnode`,
     *   `is_active`, `is_block_frontier`.
     * @param[in] is_odom Whether is odom is selected for this operation.
     * @param[in] is_navpoint Whether is navpoint is selected for this operation.
     * @param[in] is_goal Whether is goal is selected for this operation.
     * @param[in] is_boundary Whether is boundary is selected for this operation.
     */
    static inline void CreateNavNodeFromPoint(const Point3D& point, NavNodePtr& node_ptr, const bool& is_odom, 
                                              const bool& is_navpoint=false, const bool& is_goal=false, const bool& is_boundary=false) 
    {
        node_ptr = std::make_shared<NavNode>();
        node_ptr->pos_filter_vec.clear();
        node_ptr->surf_dirs_vec.clear();
        node_ptr->ctnode = NULL;
        node_ptr->is_active = true;
        node_ptr->is_block_frontier = false;
        node_ptr->is_contour_match = false;
        node_ptr->is_odom = is_odom;  
        node_ptr->is_near_nodes = true;
        node_ptr->is_wide_near = true;
        node_ptr->is_merged = false;
        node_ptr->is_covered  = (is_odom || is_navpoint || is_goal) ? true : false;
        node_ptr->is_frontier = false;
        node_ptr->is_finalized = is_navpoint ? true : false;
        node_ptr->is_traversable = is_odom;
        node_ptr->is_navpoint = is_navpoint;
        node_ptr->is_boundary = is_boundary;
        node_ptr->is_goal = is_goal;
        node_ptr->clear_dumper_count = 0;
        node_ptr->frontier_votes.clear();
        node_ptr->invalid_boundary.clear();
        node_ptr->connect_nodes.clear();
        node_ptr->poly_connects.clear();
        node_ptr->contour_connects.clear();
        node_ptr->contour_votes.clear();
        node_ptr->potential_contours.clear();
        node_ptr->trajectory_connects.clear();
        node_ptr->trajectory_votes.clear();
        node_ptr->terrain_votes.clear();
        node_ptr->free_direct = (is_odom || is_navpoint) ? NodeFreeDirect::PILLAR : NodeFreeDirect::UNKNOW;
        // planner members
        node_ptr->is_block_to_goal    = false;
        node_ptr->gscore              = FARUtil::kINF;
        node_ptr->fgscore             = FARUtil::kINF;
        node_ptr->is_traversable      = true;
        node_ptr->is_free_traversable = true;
        node_ptr->parent              = NULL;
        node_ptr->free_parent         = NULL;
        InitNodePosition(node_ptr, point);
        // Assign Global Unique ID
        AssignGlobalNodeID(node_ptr);
    }

    /**
     * @brief Clear node connect in graph.
     * @param[in] node_ptr Node ptr exposing `connect_nodes`, `poly_connects`, `potential_edges`,
     *   `id`, `edge_votes`.
     */
    static inline void ClearNodeConnectInGraph(const NavNodePtr& node_ptr) {
        if (node_ptr == NULL) return;
        // clear navigation connections
        for (const auto& cnode_ptr: node_ptr->connect_nodes) {
            FARUtil::EraseNodeFromStack(node_ptr, cnode_ptr->connect_nodes);
        }
        for (const auto& pnode_ptr: node_ptr->poly_connects) {
            FARUtil::EraseNodeFromStack(node_ptr, pnode_ptr->poly_connects);
        }
        for (const auto& pt_cnode_ptr : node_ptr->potential_edges) {
            FARUtil::EraseNodeFromStack(node_ptr, pt_cnode_ptr->potential_edges);
            pt_cnode_ptr->edge_votes.erase(node_ptr->id);
        }
        node_ptr->connect_nodes.clear();
        node_ptr->poly_connects.clear();
        node_ptr->edge_votes.clear();
        node_ptr->potential_edges.clear();
    }

    /**
     * @brief Clear goal node in graph.
     * @param[in] node_ptr Node ptr exposing `contour_connects`.
     */
    static inline void ClearGoalNodeInGraph(const NavNodePtr& node_ptr) {
        ClearNodeConnectInGraph(node_ptr);
        //DEBUG
        if (!node_ptr->contour_connects.empty()) std::cout << "DG: Goal node should not have contour connections." << std::endl;
        FARUtil::EraseNodeFromStack(node_ptr, globalGraphNodes_);
    }

    /* Add new navigation node to global graph */
    /**
     * @brief /* Add new navigation node to global graph.
     * @param[in] node_ptr Graph node used as node ptr in the connectivity or route calculation.
     */
    static inline void AddNodeToGraph(const NavNodePtr& node_ptr) {
        if (node_ptr != NULL) {
            globalGraphNodes_.push_back(node_ptr);
        } else if (FARUtil::IsDebug) {
            std::cout << "DG: exist new node pointer is NULL, fails to add into graph" << std::endl;
        }
    }

    /**
     * @brief Add poly edge.
     * @param[in] node_ptr1 Node ptr1 exposing `poly_connects`.
     * @param[in] node_ptr2 Node ptr2 exposing `poly_connects`.
     */
    static inline void AddPolyEdge(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        if (node_ptr1 == node_ptr2) return;
        if (!FARUtil::IsTypeInStack(node_ptr2, node_ptr1->poly_connects) &&
            !FARUtil::IsTypeInStack(node_ptr1, node_ptr2->poly_connects)) 
        {
            node_ptr1->poly_connects.push_back(node_ptr2);
            node_ptr2->poly_connects.push_back(node_ptr1);
        }
    }

    /**
     * @brief Remove the polygon edge between the supplied nodes.
     * @param[in] node_ptr1 Node ptr1 exposing `poly_connects`.
     * @param[in] node_ptr2 Node ptr2 exposing `poly_connects`.
     */
    static inline void ErasePolyEdge(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        // clear node2 in node1's connection
        FARUtil::EraseNodeFromStack(node_ptr2, node_ptr1->poly_connects);
        // clear node1 in node2's connection 
        FARUtil::EraseNodeFromStack(node_ptr1, node_ptr2->poly_connects);
    }

    /* Add edge for given two navigation nodes */
    /**
     * @brief /* Add edge for given two navigation nodes.
     * @param[in] node_ptr1 Node ptr1 exposing `connect_nodes`.
     * @param[in] node_ptr2 Node ptr2 exposing `connect_nodes`.
     */
    static inline void AddEdge(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        if (node_ptr1 == node_ptr2) return;
        if (!FARUtil::IsTypeInStack(node_ptr2, node_ptr1->connect_nodes) &&
            !FARUtil::IsTypeInStack(node_ptr1, node_ptr2->connect_nodes)) 
        {
            node_ptr1->connect_nodes.push_back(node_ptr2);
            node_ptr2->connect_nodes.push_back(node_ptr1);
        }
    }

    /* Erase connection between given two nodes */
    /**
     * @brief /* Erase connection between given two nodes.
     * @param[in] node_ptr1 Node ptr1 exposing `connect_nodes`.
     * @param[in] node_ptr2 Node ptr2 exposing `connect_nodes`.
     */
    static inline void EraseEdge(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        // clear node2 in node1's connection
        FARUtil::EraseNodeFromStack(node_ptr2, node_ptr1->connect_nodes);
        // clear node1 in node2's connection 
        FARUtil::EraseNodeFromStack(node_ptr1, node_ptr2->connect_nodes);
    }

    /**
     * @brief Resolve a retained navigation node by its graph identity.
     * @param[in] id Id value in the representation given by `const std::size_t id`.
     * @return The `NavNodePtr` result computed from the accepted input values.
     */
    static inline NavNodePtr MappedNavNodeFromId(const std::size_t id) {
        const auto it = idx_node_map_.find(id);
        if (it != idx_node_map_.end()) {
            return it->second;
        } else {
            return NULL;
        }
    }

    /* Clear Current Graph */
    /**
     * @brief /* Clear Current Graph.
     */
    inline void ResetCurrentGraph() {
        odom_node_ptr_     = NULL; 
        cur_internav_ptr_  = NULL; 
        last_internav_ptr_ = NULL;

        id_tracker_         = 0;
        is_bridge_internav_ = false;
        last_connect_pos_   = Point3D(0,0,0);
        
        idx_node_map_.clear();
        near_nav_nodes_.clear(); 
        wide_near_nodes_.clear(); 
        extend_match_nodes_.clear();
        margin_near_nodes_.clear();
        internav_near_nodes_.clear();
        surround_internav_nodes_.clear();
        out_contour_nodes_.clear();
        out_contour_nodes_map_.clear();
        new_nodes_.clear();
        globalGraphNodes_.clear();
    }

    /* Get Internal Values */
    /**
     * @brief /* Get Internal Values.
     * @return Current `odom_node_ptr_` value.
     */
    const NavNodePtr    GetOdomNode()         const { return odom_node_ptr_;};
    /**
     * @brief Read get nav graph from the current stored state.
     * @return Current `globalGraphNodes_` value.
     */
    const NodePtrStack& GetNavGraph()         const { return globalGraphNodes_;};
    /**
     * @brief Read get extend local node from the current stored state.
     * @return Current `extend_match_nodes_` value.
     */
    const NodePtrStack& GetExtendLocalNode()  const { return extend_match_nodes_;};
    /**
     * @brief Read get out contour nodes from the current stored state.
     * @return Current `out_contour_nodes_` value.
     */
    const NodePtrStack& GetOutContourNodes()  const { return out_contour_nodes_;};
    /**
     * @brief Read get new nodes from the current stored state.
     * @return Current `new_nodes_` value.
     */
    const NodePtrStack& GetNewNodes()         const { return new_nodes_;};
    /**
     * @brief Read get last inter nav node from the current stored state.
     * @return Current `last_internav_ptr_` value.
     */
    const NavNodePtr&   GetLastInterNavNode() const { return last_internav_ptr_;};


};



#endif
