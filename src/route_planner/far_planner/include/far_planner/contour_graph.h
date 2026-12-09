/**
 * @file contour_graph.h
 * @brief Contour graph interfaces, state and value helpers.
 */
#ifndef CONTOUR_GRAPH_H
#define CONTOUR_GRAPH_H

#include "far_planner/utility.h"

/**
 * @brief Connect pair state and value representation used by this component.
 */
struct ConnectPair
{
    cv::Point2f start_p;
    cv::Point2f end_p;

    ConnectPair() = default;
    /**
     * @brief Construct ConnectPair from the supplied dependencies and initial configuration.
     * @param[in] p1 Unused by this implementation; retained by the declared interface.
     * @param[in] p2 Unused by this implementation; retained by the declared interface.
     */
    ConnectPair(const cv::Point2f& p1, const cv::Point2f& p2):start_p(p1), end_p(p2) {}
    /**
     * @brief Construct ConnectPair from the supplied dependencies and initial configuration.
     * @param[in] p1 P1 exposing `x`, `y`.
     * @param[in] p2 P2 exposing `x`, `y`.
     */
    ConnectPair(const Point3D& p1, const Point3D& p2) {
        this->start_p.x = p1.x;
        this->start_p.y = p1.y;
        this->end_p.x = p2.x;
        this->end_p.y = p2.y;
    }

    /**
     * @brief Compare the represented values for equality.
     * @param[in] pt Pt exposing `start_p`, `end_p`.
     * @return The result of `(this->start_p == pt.start_p && this->end_p == pt.end_p) ||
     *   (this->start_p == pt.end_p && this->end_p == pt.start_p)`.
     */
    bool operator ==(const ConnectPair& pt) const 
    {
        return (this->start_p == pt.start_p && this->end_p == pt.end_p) || (this->start_p == pt.end_p && this->end_p == pt.start_p);
    }
};

/**
 * @brief Height pair state and value representation used by this component.
 */
struct HeightPair
{
    float minH;
    float maxH;
    HeightPair() = default;
    /**
     * @brief Construct HeightPair from the supplied dependencies and initial configuration.
     * @param[in] minV Unused by this implementation; retained by the declared interface.
     * @param[in] maxV Unused by this implementation; retained by the declared interface.
     */
    HeightPair(const float& minV, const float& maxV):minH(minV), maxH(maxV) {}
    /**
     * @brief Construct HeightPair from the supplied dependencies and initial configuration.
     * @param[in] p1 P1 exposing `z`.
     * @param[in] p2 P2 exposing `z`.
     */
    HeightPair(const Point3D& p1, const Point3D p2) {
        this->minH = std::min(p1.z, p2.z);
        this->maxH = std::max(p1.z, p2.z);
    }
};

/**
 * @brief Contour graph params state and value representation used by this component.
 */
struct ContourGraphParams {
    ContourGraphParams() = default;
    float kPillarPerimeter;
};

/**
 * @brief Contour geometry and connectivity associated with the retained navigation graph.
 */
class ContourGraph {
public:
    ContourGraph() = default;
    ~ContourGraph() = default;

    static CTNodeStack  contour_graph_;
    static std::vector<PointPair> global_contour_;
    static std::vector<PointPair> inactive_contour_;
    static std::vector<PointPair> unmatched_contour_;
    static std::vector<PointPair> boundary_contour_;
    static std::vector<PointPair> local_boundary_;

    /**
     * @brief Initialize configured component state and its middleware or geometry dependencies.
     * @param[in] nh ROS node handle used to create the component interfaces and load its
     *   parameters.
     * @param[in] params Params value in the representation given by `const ContourGraphParams&
     *   params`.
     */
    void Init(const rclcpp::Node::SharedPtr nh, const ContourGraphParams& params);
    
    // static functions
    /**
     * @brief static functions.
     * @param[in] odom_node_ptr Graph node used as odom node ptr in the connectivity or route
     *   calculation.
     * @param[in] filtered_contours Filtered contours geometry in the coordinate system of the other
     *   supplied geometry values.
     */
    void UpdateContourGraph(const NavNodePtr& odom_node_ptr,
                            const std::vector<std::vector<Point3D>>& filtered_contours);

    /* Match current contour with global navigation nodes */
    /**
     * @brief /* Match current contour with global navigation nodes.
     * @param[in] global_nodes Graph node used as global nodes in the connectivity or route
     *   calculation.
     * @param[in] near_nodes Graph node used as near nodes in the connectivity or route calculation.
     * @param[in,out] new_convex_vertices Graph node used as new convex vertices in the connectivity
     *   or route calculation.
     */
    void MatchContourWithNavGraph(const NodePtrStack& global_nodes,
                                  const NodePtrStack& near_nodes,
                                  CTNodeStack& new_convex_vertices);

    /**
     * @brief Extract global contours.
     */
    void ExtractGlobalContours();

    /**
     * @brief Match outrange node with ct node.
     * @param[in] out_node_ptr Out node ptr exposing `position`.
     * @param[in] near_nodes Graph node used as near nodes in the connectivity or route calculation.
     * @return The `NavNodePtr` result computed from the accepted input values.
     */
    static NavNodePtr MatchOutrangeNodeWithCTNode(const NavNodePtr& out_node_ptr, const NodePtrStack& near_nodes);

    /**
     * @brief Check whether contour line match holds for the supplied state.
     * @param[in] inNode_ptr In node ptr exposing `ctnode`, `position`.
     * @param[in] outNode_ptr Out node ptr exposing `position`.
     * @param[in,out] matched_ctnode Graph node used as matched ctnode in the connectivity or route
     *   calculation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsContourLineMatch(const NavNodePtr& inNode_ptr, const NavNodePtr& outNode_ptr, CTNodePtr& matched_ctnode);

    /**
     * @brief Check whether nav nodes connect from contour holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `is_odom`, `ctnode`.
     * @param[in] node_ptr2 Node ptr2 exposing `is_odom`, `ctnode`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsNavNodesConnectFromContour(const NavNodePtr& node_ptr1, 
                                             const NavNodePtr& node_ptr2);

    /**
     * @brief Check whether ct nodes connect from contour holds for the supplied state.
     * @param[in] ctnode1 Ctnode1 exposing `poly_ptr`, `position`, `front`, `back`.
     * @param[in] ctnode2 Ctnode2 exposing `poly_ptr`, `position`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsCTNodesConnectFromContour(const CTNodePtr& ctnode1, 
                                            const CTNodePtr& ctnode2);

    /**
     * @brief Check whether nav nodes connect free polygon holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `is_navpoint`, `position`, `is_odom`, `is_boundary`.
     * @param[in] node_ptr2 Node ptr2 exposing `is_navpoint`, `position`, `is_odom`, `is_boundary`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsNavNodesConnectFreePolygon(const NavNodePtr& node_ptr1,
                                             const NavNodePtr& node_ptr2);

    /**
     * @brief Check whether nav to goal connect free polygon holds for the supplied state.
     * @param[in] node_ptr Node ptr exposing `position`, `is_frontier`, `is_boundary`.
     * @param[in] goal_ptr Goal ptr exposing `position`, `is_boundary`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsNavToGoalConnectFreePolygon(const NavNodePtr& node_ptr,
                                              const NavNodePtr& goal_ptr);

    /**
     * @brief Check whether point3 d connect free polygon holds for the supplied state.
     * @param[in] p1 P1 geometry in the coordinate system of the other supplied geometry values.
     * @param[in] p2 P2 geometry in the coordinate system of the other supplied geometry values.
     * @return The result of `ContourGraph::IsPointsConnectFreePolygon(cedge, ori_cedge, h_pair,
     *   is_global_check)`.
     */
    static bool IsPoint3DConnectFreePolygon(const Point3D& p1, const Point3D& p2);

    /**
     * @brief Check whether edge collide boundary holds for the supplied state.
     * @param[in] p1 P1 geometry in the coordinate system of the other supplied geometry values.
     * @param[in] p2 P2 geometry in the coordinate system of the other supplied geometry values.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsEdgeCollideBoundary(const Point3D& p1, const Point3D& p2);

    /**
     * @brief Check whether points connect free polygon holds for the supplied state.
     * @param[in] cedge Cedge exposing `start_p`, `end_p`.
     * @param[in] bd_cedge Bd cedge value in the representation given by `const ConnectPair&
     *   bd_cedge`.
     * @param[in] h_pair H pair value in the representation given by `const HeightPair h_pair`.
     * @param[in] is_global_check Whether is global check is selected for this operation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsPointsConnectFreePolygon(const ConnectPair& cedge,
                                           const ConnectPair& bd_cedge,
                                           const HeightPair h_pair,
                                           const bool& is_global_check);

    /**
     * @brief Match ct node with nav node.
     * @param[in] ctnode_ptr Ctnode ptr exposing `is_global_match`, `nav_node_id`.
     * @param[in] node_ptr Node ptr exposing `id`, `ctnode`, `is_contour_match`.
     */
    static inline void MatchCTNodeWithNavNode(const CTNodePtr& ctnode_ptr, const NavNodePtr& node_ptr) {
        if (ctnode_ptr == NULL || node_ptr == NULL) return;
        ctnode_ptr->is_global_match = true;
        ctnode_ptr->nav_node_id = node_ptr->id;
        node_ptr->ctnode = ctnode_ptr;
        node_ptr->is_contour_match = true;
    }

    /**
     * @brief Reproject point outside polygons.
     * @param[in,out] point Point exposing `z`.
     * @param[in] free_radius Free radius value in the representation given by `const float&
     *   free_radius`.
     * @return Current `is_inside_poly` value.
     */
    static bool ReprojectPointOutsidePolygons(Point3D& point, const float& free_radius);

    /**
     * @brief Add contour to sets.
     * @param[in] node_ptr1 Node ptr1 exposing `id`, `is_boundary`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `is_boundary`.
     */
    static void AddContourToSets(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2);

    /**
     * @brief Delete contour from sets.
     * @param[in] node_ptr1 Node ptr1 exposing `id`, `is_boundary`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `is_boundary`.
     */
    static void DeleteContourFromSets(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2);

    /**
     * @brief Check whether point in vetex angle restriction holds for the supplied state.
     * @param[in] ctnode Graph node used as ctnode in the connectivity or route calculation.
     * @param[in] end_p End p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsPointInVetexAngleRestriction(const CTNodePtr& ctnode, const Point3D end_p);

    /**
     * @brief Reset current contour.
     */
    void ResetCurrentContour();

private:
    rclcpp::Node::SharedPtr nh_;
    static CTNodeStack polys_ctnodes_;
    static PolygonStack contour_polygons_;
    ContourGraphParams ctgraph_params_;
    float ALIGN_ANGLE_COS;
    NavNodePtr odom_node_ptr_ = NULL;
    bool is_robot_inside_poly_ = false;

    // global contour set
    static std::unordered_set<NavEdge, navedge_hash> global_contour_set_;
    static std::unordered_set<NavEdge, navedge_hash> boundary_contour_set_;

    
    /* static private functions */
    /**
     * @brief /* static private functions.
     * @param[in] ctnode_ptr Ctnode ptr exposing `free_direct`.
     */
    inline void AddCTNodeToGraph(const CTNodePtr& ctnode_ptr) {
        if (ctnode_ptr == NULL && ctnode_ptr->free_direct == NodeFreeDirect::UNKNOW) {
            if (FARUtil::IsDebug) RCLCPP_ERROR(nh_->get_logger(), "CG: Add ctnode to contour graph fails, ctnode is invaild.");
            return;
        }
        ContourGraph::contour_graph_.push_back(ctnode_ptr);
    }

    /**
     * @brief Add poly to contour polygon.
     * @param[in] poly_ptr Poly ptr exposing `vertices`.
     */
    inline void AddPolyToContourPolygon(const PolygonPtr& poly_ptr) {
        if (poly_ptr == NULL || poly_ptr->vertices.empty()) {
            if (FARUtil::IsDebug) RCLCPP_ERROR(nh_->get_logger(), "CG: Add polygon fails, polygon is invaild.");
            return;
        }
        ContourGraph::contour_polygons_.push_back(poly_ptr);
    } 

    /**
     * @brief Check whether active edge holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `is_active`.
     * @param[in] node_ptr2 Node ptr2 exposing `is_active`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline bool IsActiveEdge(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        if (node_ptr1->is_active && node_ptr2->is_active) {
            return true;
        }
        return false;
    }

    /**
     * @brief Add connect.
     * @param[in] ctnode_ptr1 Ctnode ptr1 exposing `connect_nodes`.
     * @param[in] ctnode_ptr2 Ctnode ptr2 exposing `connect_nodes`.
     */
    inline void AddConnect(const CTNodePtr& ctnode_ptr1, const CTNodePtr& ctnode_ptr2) {
        if (ctnode_ptr1 != ctnode_ptr2 &&
            !FARUtil::IsTypeInStack(ctnode_ptr2, ctnode_ptr1->connect_nodes) &&
            !FARUtil::IsTypeInStack(ctnode_ptr1, ctnode_ptr2->connect_nodes))
        {
            ctnode_ptr1->connect_nodes.push_back(ctnode_ptr2);
            ctnode_ptr2->connect_nodes.push_back(ctnode_ptr1);
        }
    }

    /**
     * @brief Check whether in match height holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `position`.
     * @param[in] node_ptr2 Node ptr2 exposing `position`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    template <typename NodeType1, typename NodeType2>
    static inline bool IsInMatchHeight(const NodeType1& node_ptr1, const NodeType2& node_ptr2) {
        if (abs(node_ptr1->position.z - node_ptr2->position.z) < FARUtil::kTolerZ) {
            return true;
        }
        return false;
    }

    /**
     * @brief Check whether edge overlap in height holds for the supplied state.
     * @param[in] cur_hpair Cur hpair exposing `maxH`, `minH`.
     * @param[in] ref_hpair Ref hpair exposing `minH`, `maxH`.
     * @param[in] is_extend Whether is extend is selected for this operation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static inline bool IsEdgeOverlapInHeight(const HeightPair& cur_hpair, HeightPair ref_hpair, const bool is_extend=true) {
        if (is_extend) {
            ref_hpair.minH -= FARUtil::kTolerZ, ref_hpair.maxH += FARUtil::kTolerZ;
        }
        if (cur_hpair.maxH < ref_hpair.minH || cur_hpair.minH > ref_hpair.maxH) {
            return false;
        }
        return true;
    }

    /**
     * @brief Check whether edge in local range holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `is_near_nodes`.
     * @param[in] node_ptr2 Node ptr2 exposing `is_near_nodes`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static inline bool IsEdgeInLocalRange(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        if (node_ptr1->is_near_nodes || node_ptr2->is_near_nodes || FARUtil::IsNodeInLocalRange(node_ptr1) || FARUtil::IsNodeInLocalRange(node_ptr2)) {
            return true;
        }
        return false;
    }

    /**
     * @brief Compute the projected contour direction associated with this graph node.
     * @param[in] node ROS node or graph node addressed by this operation; the declared type
     *   determines which.
     * @return Current `project_dir` value.
     */
    template <typename NodeType>
    static inline cv::Point2f NodeProjectDir(const NodeType& node) {
        cv::Point2f project_dir(0,0);
        if (node->free_direct != NodeFreeDirect::PILLAR && node->free_direct != NodeFreeDirect::UNKNOW) {
            const Point3D topo_dir = FARUtil::SurfTopoDirect(node->surf_dirs);
            if (node->free_direct == NodeFreeDirect::CONCAVE) {
                project_dir = cv::Point2f(topo_dir.x, topo_dir.y);
            } else {
                project_dir = cv::Point2f(-topo_dir.x, -topo_dir.y);
            }
        }
        return project_dir;
    }

    /**
     * @brief Project node.
     * @param[in] node ROS node or graph node addressed by this operation; the declared type
     *   determines which.
     * @param[in] dist Dist value in the representation given by `const float& dist`.
     * @return The result of `node_cv + dist * dir`.
     */
    template <typename NodeType>
    static inline cv::Point2f ProjectNode(const NodeType& node, const float& dist) {
        const cv::Point2f node_cv = cv::Point2f(node->position.x, node->position.y);
        const cv::Point2f dir = NodeProjectDir(node);
        return node_cv + dist * dir;
    }

    /**
     * @brief Remove match with nav node.
     * @param[in] node_ptr Node ptr exposing `is_contour_match`, `ctnode`.
     */
    static inline void RemoveMatchWithNavNode(const NavNodePtr& node_ptr) {
        if (!node_ptr->is_contour_match) return;
        node_ptr->ctnode->is_global_match = false;
        node_ptr->ctnode->nav_node_id = 0;
        node_ptr->ctnode = NULL;
        node_ptr->is_contour_match = false;
    }

    /**
     * @brief extract necessary ctnodes that are essential for contour construction
     */
    void EnclosePolygonsCheck();

    /**
     * @brief Find the first matched contour node associated with the supplied node.
     * @param[in] ctnode_ptr Ctnode ptr exposing `is_global_match`, `front`.
     * @return The `CTNodePtr` result computed from the accepted input values.
     */
    CTNodePtr FirstMatchedCTNode(const CTNodePtr& ctnode_ptr);

    /**
     * @brief Update odom free position.
     * @param[in] odom_ptr Odom ptr exposing `position`.
     * @param[in,out] global_free_p Global free p geometry in the coordinate system of the other
     *   supplied geometry values.
     */
    void UpdateOdomFreePosition(const NavNodePtr& odom_ptr, Point3D& global_free_p);

    /**
     * @brief Check whether ct nodes connect within order holds for the supplied state.
     * @param[in] ctnode1 Ctnode1 exposing `poly_ptr`, `front`, `position`.
     * @param[in] ctnode2 Ctnode2 exposing `poly_ptr`, `position`.
     * @param[in,out] block_vertex Graph node used as block vertex in the connectivity or route
     *   calculation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsCTNodesConnectWithinOrder(const CTNodePtr& ctnode1, const CTNodePtr& ctnode2,
                                            CTNodePtr& block_vertex);

    /**
     * @brief Reproject edge.
     * @param[in] node1 Node1 exposing `position`, `is_contour_match`, `ctnode`, `free_direct`.
     * @param[in] node2 Node2 exposing `position`, `is_contour_match`, `ctnode`, `free_direct`.
     * @param[in] dist Dist value in the representation given by `const float& dist`.
     * @param[in] is_global_check Whether is global check is selected for this operation.
     * @return Current `edgeOut` value.
     */
    static ConnectPair ReprojectEdge(const NavNodePtr& node1, const NavNodePtr& node2, const float& dist, const bool& is_global_check);

    /**
     * @brief Reproject edge.
     * @param[in] node1 Node1 exposing `position`.
     * @param[in] node2 Node2 exposing `position`.
     * @param[in] dist Dist value in the representation given by `const float& dist`.
     * @return Current `edgeOut` value.
     */
    static ConnectPair ReprojectEdge(const CTNodePtr& node1, const NavNodePtr& node2, const float& dist);

    /**
     * @brief Check whether edge collide poly holds for the supplied state.
     * @param[in] poly Poly geometry in the coordinate system of the other supplied geometry values.
     * @param[in] edge Edge value in the representation given by `const ConnectPair& edge`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsEdgeCollidePoly(const PointStack& poly, const ConnectPair& edge);

    /**
     * @brief Check whether edge collide segment holds for the supplied state.
     * @param[in] line Line exposing `first`, `second`.
     * @param[in] edge Edge exposing `start_p`, `end_p`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsEdgeCollideSegment(const PointPair& line, const ConnectPair& edge);

    /**
     * @brief Check whether ct match line free polygon holds for the supplied state.
     * @param[in] matched_ctnode Matched ctnode exposing `position`.
     * @param[in] matched_navnode Matched navnode exposing `position`.
     * @param[in] is_global_check Whether is global check is selected for this operation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsCTMatchLineFreePolygon(const CTNodePtr& matched_ctnode, const NavNodePtr& matched_navnode, const bool& is_global_check);

    /**
     * @brief Check whether valid boundary holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `invalid_boundary`, `position`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `position`.
     * @param[in,out] is_new Whether is new is selected for this operation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static bool IsValidBoundary(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2, bool& is_new);

    /**
     * @brief Check whether need global check holds for the supplied state.
     * @param[in] p1 P1 geometry in the coordinate system of the other supplied geometry values.
     * @param[in] p2 P2 geometry in the coordinate system of the other supplied geometry values.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline static bool IsNeedGlobalCheck(const Point3D& p1, const Point3D& p2) {
        if (!FARUtil::IsPointInLocalRange(p1) || !FARUtil::IsPointInLocalRange(p2)) {
            return true;
        }
        return false;
    }

    /**
     * @brief Check whether overlap range holds for the supplied state.
     * @param[in] hpair Hpair exposing `maxH`, `minH`.
     * @param[in] hpairRef Hpair ref exposing `minH`, `maxH`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    static inline bool IsOverlapRange(const HeightPair& hpair, const HeightPair& hpairRef) {
        if (hpair.maxH > hpairRef.minH - FARUtil::kTolerZ || hpair.minH < hpairRef.maxH + FARUtil::kTolerZ) {
            return true;
        }
        return false;
    }

    /**
     * @brief Clear contour graph.
     */
    inline void ClearContourGraph() {
        ContourGraph::polys_ctnodes_.clear();
        ContourGraph::contour_graph_.clear();
        ContourGraph::contour_polygons_.clear(); 
    }

    /**
     * @brief Check whether a pillar polygon holds for the supplied state.
     * @param[in] vertex_points Vertex points geometry in the coordinate system of the other
     *   supplied geometry values.
     * @param[in,out] perimeter Perimeter value checked against `ctgraph_params_.kPillarPerimeter`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsAPillarPolygon(const PointStack& vertex_points, float& perimeter);

    /**
     * @brief Create ct node.
     * @param[in] pos Pos geometry in the coordinate system of the other supplied geometry values.
     * @param[in,out] ctnode_ptr Ctnode ptr exposing `position`, `front`, `back`, `is_global_match`,
     *   `is_contour_necessary`.
     * @param[in] poly_ptr Poly ptr value in the representation given by `const PolygonPtr&
     *   poly_ptr`.
     * @param[in] is_pillar Whether is pillar is selected for this operation.
     */
    void CreateCTNode(const Point3D& pos, CTNodePtr& ctnode_ptr, const PolygonPtr& poly_ptr, const bool& is_pillar);

    /**
     * @brief Create polygon.
     * @param[in] poly_points Poly points geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in,out] poly_ptr Poly ptr exposing `N`, `vertices`, `is_robot_inside`, `is_pillar`,
     *   `perimeter`.
     */
    void CreatePolygon(const PointStack& poly_points, PolygonPtr& poly_ptr);

    /**
     * @brief Select the nearest eligible navigation node for a contour node.
     * @param[in] ctnode_ptr Ctnode ptr exposing `free_direct`, `surf_dirs`, `position`.
     * @param[in] near_nodes Graph node used as near nodes in the connectivity or route calculation.
     * @return Current `nearest_node` value.
     */
    NavNodePtr NearestNavNodeForCTNode(const CTNodePtr& ctnode_ptr, const NodePtrStack& near_nodes);

    /**
     * @brief Analyze convexity of ct node.
     * @param[in] ctnode_ptr Ctnode ptr exposing `surf_dirs`, `poly_ptr`, `free_direct`, `position`.
     */
    void AnalysisConvexityOfCTNode(const CTNodePtr& ctnode_ptr);
    
    /* Analysis CTNode surface angle */
    /**
     * @brief /* Analysis CTNode surface angle.
     * @param[in] contour_graph Graph node used as contour graph in the connectivity or route
     *   calculation.
     */
    void AnalysisSurfAngleAndConvexity(const CTNodeStack& contour_graph);


};



#endif