/**
 * @file graph_extractor.h
 * @brief Graph extractor interfaces, state and value helpers.
 */
#ifndef GRAPH_EXTRACTOR_H
#define GRAPH_EXTRACTOR_H

#include <rclcpp/rclcpp.hpp>
#include <iostream>
#include <fstream>
#include <vector>
#include <unordered_map>

#include <std_msgs/msg/string.hpp>

#include <visibility_graph_msg/msg/graph.hpp> 
#include <visibility_graph_msg/msg/node.hpp> 

#include <std_srvs/srv/trigger.hpp>  // instead of std_srvs/Trigger.h

#include <geometry_msgs/msg/point.hpp>  // instead of geometry_msgs/Point.h

#include <visualization_msgs/msg/marker.hpp>  // instead of visualization_msgs/Marker.h
#include <visualization_msgs/msg/marker_array.hpp>  // instead of visualization_msgs/MarkerArray.h

#include "boundary_handler/point_struct.h"

typedef visualization_msgs::msg::Marker Marker;
typedef visualization_msgs::msg::MarkerArray MarkerArray;

typedef std::pair<Point3D, Point3D> PointPair;
typedef std::vector<Point3D> PointStack;

/**
 * @brief Viz color states and diagnostic values.
 */
enum VizColor {
    RED = 0,
    ORANGE = 1,
    BLACK = 2,
    YELLOW = 3,
    BLUE = 4,
    GREEN = 5,
    EMERALD = 6,
    WHITE = 7,
    MAGNA = 8,
    PURPLE = 9
};

/**
 * @brief Node free direct states and diagnostic values.
 */
enum NodeFreeDirect {
  UNKNOW  =  0,
  CONVEX  =  1,
  CONCAVE =  2,
  PILLAR  =  3
};

/**
 * @brief Polygon state and value representation used by this component.
 */
struct Polygon
{
  Polygon() = default;
  std::size_t N;
  std::vector<Point3D> vertices;
  bool is_robot_inside;
};

typedef std::shared_ptr<Polygon> PolygonPtr;
typedef std::vector<PolygonPtr> PolygonStack;

/**
 * @brief Nav node state and value representation used by this component.
 */
struct NavNode {
    NavNode() = default;
    std::size_t id;
    Point3D position;
    NodeFreeDirect free_direct;
    PointPair surf_dirs;
    PolygonPtr poly_ptr;

    bool is_covered;
    bool is_frontier;
    bool is_navpoint;
    bool is_boundary;
    std::vector<std::size_t> connect_idxs;
    std::vector<std::shared_ptr<NavNode>> connect_nodes;

    std::vector<std::size_t> poly_idxs;
    std::vector<std::shared_ptr<NavNode>> poly_connects;

    std::vector<std::size_t> contour_idxs;
    std::vector<std::shared_ptr<NavNode>> contour_connects;

    std::vector<std::size_t> traj_idxs;
    std::vector<std::shared_ptr<NavNode>> traj_connects;
};

typedef std::shared_ptr<NavNode> NavNodePtr;
typedef std::vector<NavNodePtr> NodePtrStack;

/**
 * @brief Graph extractor params state and value representation used by this component.
 */
struct GraphExtractorParams {
    GraphExtractorParams() = default;
    std::string frame_id;
    std::string vgraph_path;
    std::string bd_file_path;
    std::string traj_file_path;
    float viz_scale_ratio;
    float height_tolz;
};

/**
 * @brief Boundary/trajectory visibility-graph extraction and visualization tool.
 */
class GraphExtractor {
public:
    /**
     * @brief Construct GraphExtractor from the supplied dependencies and initial configuration.
     */
    GraphExtractor();
    ~GraphExtractor() = default;

    /**
     * @brief Initialize configured component state and its middleware or geometry dependencies.
     */
    void Init();
    /**
     * @brief Run the owned processing loop until its configured completion or stop condition.
     */
    void Run();
    /**
     * @brief Execute one iteration of the component processing loop.
     */
    void Loop();

    /**
     * @brief Read get node handle from the current stored state.
     * @return Current `nh_` value.
     */
    rclcpp::Node::SharedPtr GetNodeHandle() { return nh_; }

private:
    rclcpp::Node::SharedPtr nh_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr graph_viz_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr viz_node_pub_;

    std::size_t id_ = 0;

    GraphExtractorParams ge_params_;
    PolygonStack extracted_polys_;
    NodePtrStack extracted_graph_;
    MarkerArray graph_marker_array_;
    std::size_t robot_id_;

    Point3D free_p_;
    PointStack traj_;

    PointCloudPtr boundary_ptr_;

    /**
     * @brief Load parmas.
     */
    void LoadParmas();

    /**
     * @brief Construct a visibility graph from the supplied obstacle polygons.
     * @param[in] polysIn Polys in value in the representation given by `const PolygonStack&
     *   polysIn`.
     * @param[in,out] graphOut Graph node used as graph out in the connectivity or route
     *   calculation.
     */
    void ConstructVGraph(const PolygonStack& polysIn, NodePtrStack& graphOut);

    /**
     * @brief Replace the configured marker.
     * @param[in] color Color value in the representation given by `const VizColor& color`.
     * @param[in] ns Ns text used by this operation.
     * @param[in] scale Scale exposing `x`, `y`, `z`.
     * @param[in] alpha Alpha value in the representation given by `const float alpha`.
     * @param[in,out] scan_marker Scan marker exposing `header`, `id`, `ns`, `action`, `scale`.
     */
    void SetMarker(const VizColor& color, 
                   const std::string& ns,
                   const float scale,
                   const float alpha, 
                   Marker& scan_marker);

    /**
     * @brief Replace the configured color.
     * @param[in] color Color value checked against `VizColor`.
     * @param[in] alpha Alpha value in the representation given by `const float alpha`.
     * @param[in,out] scan_marker Scan marker exposing `color`.
     */
    void SetColor(const VizColor& color, const float alpha, Marker& scan_marker);

    /**
     * @brief Read boundary file.
     * @param[in] bd_cloud Bd cloud geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param polysOut Polys out value in the representation given by `PolygonStack& polysOut`.
     */
    void ReadBoundaryFile(const PointCloudPtr& bd_cloud, PolygonStack& polysOut);

    /**
     * @brief Read traj file.
     * @param free_p Free p exposing `x`, `y`, `z`.
     */
    void ReadTrajFile(Point3D& free_p);

    /**
     * @brief Filter poly boundary.
     * @param[in] bd_cloud Bd cloud exposing `points`.
     * @param[in,out] polysOut Polys out value in the representation given by `PolygonStack&
     *   polysOut`.
     */
    void FilterPolyBoundary(const PointCloudPtr& bd_cloud, PolygonStack& polysOut);

    /**
     * @brief Check whether valid connect holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `contour_idxs`, `position`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `position`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsValidConnect(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2);

    /**
     * @brief Analyze convexity.
     * @param[in] node_ptr Node ptr exposing `surf_dirs`, `free_direct`, `position`.
     * @param[in] poly_ptr Poly ptr exposing `vertices`.
     */
    void AnalysisConvexity(const NavNodePtr& node_ptr, const PolygonPtr& poly_ptr);

    /**
     * @brief Check whether out reduced dirs holds for the supplied state.
     * @param[in] diff_p Diff p exposing `normalize_flat`.
     * @param[in] surf_dirs Surf dirs exposing `second`, `first`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsOutReducedDirs(const Point3D& diff_p, const PointPair& surf_dirs);

    /**
     * @brief Check whether nav nodes connect free polygon holds for the supplied state.
     * @param[in] node_ptr1 Graph node used as node ptr1 in the connectivity or route calculation.
     * @param[in] node_ptr2 Graph node used as node ptr2 in the connectivity or route calculation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsNavNodesConnectFreePolygon(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2);

    /**
     * @brief Check whether edge collide segment holds for the supplied state.
     * @param[in] line Line exposing `first`, `second`.
     * @param[in] edge Edge exposing `first`, `second`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsEdgeCollideSegment(const PointPair& line, const PointPair& edge);

    /**
     * @brief Reproject edge.
     * @param[in] node_ptr1 Node ptr1 exposing `free_direct`, `position`, `surf_dirs`.
     * @param[in] node_ptr2 Node ptr2 exposing `free_direct`, `position`, `surf_dirs`.
     * @param[in] dist Dist value in the representation given by `const float& dist`.
     * @return Current `edgeOut` value.
     */
    PointPair ReprojectEdge(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2, const float& dist);

    /**
     * @brief Save the current vgraph to a vgh file
     * 
     * @param graphIn current stored v-graph
     */
    void SaveVGraph(const NodePtrStack& graphIn);

    /**
     * @brief Visualize graph.
     * @param[in] graphIn Graph node used as graph in in the connectivity or route calculation.
     */
    void VisualizeGraph(const NodePtrStack& graphIn);

    /**
     * @brief Visualize free point.
     * @param[in] free_p Free p exposing `x`, `y`, `z`.
     */
    void VisualizeFreePoint(const Point3D& free_p);

    /**
     * @brief Create nav node.
     * @param[in] p P geometry in the coordinate system of the other supplied geometry values.
     * @param[in,out] node_ptr Node ptr exposing `position`, `id`, `free_direct`, `is_covered`,
     *   `is_frontier`.
     */
    void CreateNavNode(const Point3D& p, NavNodePtr& node_ptr);

    /**
     * @brief Check whether in direct constraint holds for the supplied state.
     * @param[in] node_ptr1 Node ptr1 exposing `free_direct`, `position`, `surf_dirs`.
     * @param[in] node_ptr2 Node ptr2 exposing `position`, `free_direct`, `surf_dirs`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsInDirectConstraint(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2);


    /**
     * @brief encode graph to ros graph message
     * 
     * @param graphIn current stored v-graph
     * @param graphOut [out] the encoded v-graph message
     */
    void EncodeGraph(const NodePtrStack& graphIn, visibility_graph_msg::msg::Graph& graphOut);

    /**
     * @brief Copy Cartesian point coordinates into a geometry message.
     * @param[in] p P exposing `x`, `y`, `z`.
     * @return Current `geo_p` value.
     */
    template <typename Point>
    geometry_msgs::msg::Point inline ToGeoMsgP(const Point& p) {
        geometry_msgs::msg::Point geo_p;
        geo_p.x = p.x;
        geo_p.y = p.y; 
        geo_p.z = p.z;
        return geo_p;
    }

    /**
     * @brief Check whether type in stack holds for the supplied state.
     * @param[in] elem Elem value in the representation given by `const T& elem`.
     * @param[in] T_stack T stack elements in the ordering required by the declared container type.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    template <typename T>
    inline bool IsTypeInStack(const T& elem, const std::vector<T>& T_stack) {
        if (std::find(T_stack.begin(), T_stack.end(), elem) != T_stack.end()) {
            return true;
        }
        return false;
    }

    /**
     * @brief Connect boundary.
     * @param[in] node_ptr1 Node ptr1 exposing `contour_idxs`, `id`, `contour_connects`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `contour_idxs`, `contour_connects`.
     */
    inline void ConnectBoundary(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        if (node_ptr1 == node_ptr2) return;
        if (this->IsTypeInStack(node_ptr2->id, node_ptr1->contour_idxs)) return;
        node_ptr1->contour_idxs.push_back(node_ptr2->id);
        node_ptr2->contour_idxs.push_back(node_ptr1->id);
        node_ptr1->contour_connects.push_back(node_ptr2);
        node_ptr2->contour_connects.push_back(node_ptr1);
    }

    /**
     * @brief Connect v edge.
     * @param[in] node_ptr1 Node ptr1 exposing `poly_idxs`, `id`, `poly_connects`, `connect_idxs`,
     *   `connect_nodes`.
     * @param[in] node_ptr2 Node ptr2 exposing `id`, `poly_idxs`, `poly_connects`, `connect_idxs`,
     *   `connect_nodes`.
     */
    inline void ConnectVEdge(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        if (node_ptr1 == node_ptr2) return;
        // poly connects
        if (!this->IsTypeInStack(node_ptr2->id, node_ptr1->poly_idxs)) {
            node_ptr1->poly_idxs.push_back(node_ptr2->id);
            node_ptr2->poly_idxs.push_back(node_ptr1->id);
            node_ptr1->poly_connects.push_back(node_ptr2);
            node_ptr2->poly_connects.push_back(node_ptr1);
        }
        // graph connects
        if (!this->IsTypeInStack(node_ptr2->id, node_ptr1->connect_idxs)) {
            node_ptr1->connect_idxs.push_back(node_ptr2->id);
            node_ptr2->connect_idxs.push_back(node_ptr1->id);
            node_ptr1->connect_nodes.push_back(node_ptr2);
            node_ptr2->connect_nodes.push_back(node_ptr1);
        }
    }

    /**
     * @brief Reset graph.
     * @param[in,out] graphOut Graph node used as graph out in the connectivity or route
     *   calculation.
     */
    inline void ResetGraph(NodePtrStack& graphOut) {
        graphOut.clear();
    }

    /**
     * @brief Compute the wrapped index used for cyclic polygon traversal.
     * @param[in] a A value in the representation given by `const int& a`.
     * @param[in] b B value in the representation given by `const int& b`.
     * @return The result of `(b + (a % b)) % b`.
     */
    inline int Mod(const int& a, const int& b) {
        return (b + (a % b)) % b;
    }

    /**
     * @brief Create polygon.
     * @param[in] poly_points Poly points geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in,out] poly_ptr Poly ptr exposing `N`, `vertices`, `is_robot_inside`.
     * @param[in] free_p Free p geometry in the coordinate system of the other supplied geometry
     *   values.
     */
    inline void CreatePolygon(const PointStack& poly_points, PolygonPtr& poly_ptr, const Point3D& free_p) {
        poly_ptr = std::make_shared<Polygon>();
        poly_ptr->N = poly_points.size();
        poly_ptr->vertices = poly_points;
        poly_ptr->is_robot_inside = this->PointInsideAPoly(poly_points, free_p);
    }

    /**
     * @brief Convert graph to msg.
     * @param[in] graph Graph node used as graph in the connectivity or route calculation.
     * @param[in,out] graph_msg Graph msg exposing `header`, `robot_id`.
     */
    inline void ConvertGraphToMsg(const NodePtrStack& graph, visibility_graph_msg::msg::Graph& graph_msg) {
        graph_msg.header.frame_id = ge_params_.frame_id;
        graph_msg.header.stamp = nh_->now();
        graph_msg.robot_id = robot_id_;
        EncodeGraph(graph, graph_msg);
    }

    /**
     * @brief Add node ptr to graph.
     * @param[in] node_ptr Graph node used as node ptr in the connectivity or route calculation.
     * @param[in,out] graphOut Graph node used as graph out in the connectivity or route
     *   calculation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline bool AddNodePtrToGraph(const NavNodePtr& node_ptr, NodePtrStack& graphOut) {
        if (node_ptr != NULL) {
            graphOut.push_back(node_ptr);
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
    inline bool IsConvexConnect(const NavNodePtr& node_ptr1, const NavNodePtr& node_ptr2) {
        if (node_ptr1->free_direct != NodeFreeDirect::CONCAVE && 
            node_ptr2->free_direct != NodeFreeDirect::CONCAVE)
        {
            return true;
        }
        return false;
    }

    /**
     * @brief Combine the paired surface directions into a normalized planar topology direction.
     * @param[in] dirs Dirs exposing `first`, `second`.
     * @param[in,out] _is_wall Whether is wall is selected for this operation.
     * @return The `Point3D` result computed from the accepted input values.
     */
    inline Point3D SurfTopoDirect(const PointPair& dirs, bool& _is_wall) {
        const Point3D topo_dir = dirs.first + dirs.second;
        _is_wall = false;
        if (topo_dir.norm_flat() > 1e-7) {
            return topo_dir.normalize_flat();
        } else {
            _is_wall = true;
            return Point3D(0,0,0);
        }
    }

    /**
     * @brief Test a planar point against the supplied polygon boundary.
     * @param[in] poly Poly geometry in the coordinate system of the other supplied geometry values.
     * @param[in] p P exposing `y`, `x`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    template <typename Point>
    inline bool PointInsideAPoly(const std::vector<Point>& poly, const Point& p) {
        // By Randolph Franklin, https://www.eecs.umich.edu/courses/eecs380/HANDOUTS/PROJ2/InsidePoly.html
        int i, j, c = 0;
        int npol = poly.size();
        if (npol < 3) {
            RCLCPP_INFO(nh_->get_logger(), "The vertices number of a polygon is less than 3.");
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
     * @param[in] poly Poly geometry in the coordinate system of the other supplied geometry values.
     * @param[in] ev_p Ev p geometry in the coordinate system of the other supplied geometry values.
     * @param[in] free_p Free p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    template <typename Point>
    inline bool IsConvexPoint(const std::vector<Point>& poly, const Point& ev_p, const Point& free_p) {
        const bool in_or_out = this->PointInsideAPoly(poly, free_p);
        if (!this->PointInsideAPoly(poly, ev_p) == in_or_out) {
            return true;
        } 
        return false;
    }
    
};

#endif