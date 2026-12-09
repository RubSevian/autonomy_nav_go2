/**
 * @file decoder_node.h
 * @brief Decoder node interfaces, state and value helpers.
 */
#ifndef GRAPH_DECODER_H
#define GRAPH_DECODER_H

#include <rclcpp/rclcpp.hpp>
#include <iostream>
#include <fstream>
#include <vector>
#include <unordered_map>
#include <std_msgs/msg/string.hpp>
#include <visibility_graph_msg/msg/graph.hpp>
#include <visibility_graph_msg/msg/node.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <geometry_msgs/msg/point.hpp>

#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "graph_decoder/point_struct.h"

typedef visualization_msgs::msg::Marker Marker;
typedef visualization_msgs::msg::MarkerArray MarkerArray;

typedef std::pair<Point3D, Point3D> PointPair;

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
 * @brief Nav node state and value representation used by this component.
 */
struct NavNode {
    NavNode() = default;
    std::size_t id;
    Point3D position;
    NodeFreeDirect free_direct;
    PointPair surf_dirs;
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
 * @brief Graph decoder params state and value representation used by this component.
 */
struct GraphDecoderParams {
    GraphDecoderParams() = default;
    std::string frame_id;
    float viz_scale_ratio;
};

/**
 * @brief Graph decoder state and value representation used by this component.
 */
class GraphDecoder {
public:
    /**
     * @brief Construct GraphDecoder from the supplied dependencies and initial configuration.
     */
    GraphDecoder();
    ~GraphDecoder() = default;

    /**
     * @brief Initialize configured component state and its middleware or geometry dependencies.
     */
    void Init(); // ROS init
    /**
     * @brief ROS init.
     * @return Current `nh_` value.
     */
    rclcpp::Node::SharedPtr GetNodeHandle() { return nh_; }

    /**
     * @brief Execute one iteration of the component processing loop.
     */
    void Loop();

private:
    rclcpp::Node::SharedPtr nh_;

    rclcpp::Subscription<visibility_graph_msg::msg::Graph>::SharedPtr graph_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr save_graph_sub_, read_graph_sub_;
    rclcpp::Publisher<MarkerArray>::SharedPtr graph_viz_pub_;
    rclcpp::Publisher<visibility_graph_msg::msg::Graph>::SharedPtr graph_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr request_graph_service_;

    GraphDecoderParams gd_params_;
    NodePtrStack received_graph_;
    MarkerArray graph_marker_array_;
    std::size_t robot_id_;

    /**
     * @brief Load parmas.
     */
    void LoadParmas();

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

    // Topic Callbacks
    /**
     * @brief Topic Callbacks.
     * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
     *   callback.
     */
    void GraphCallBack(const visibility_graph_msg::msg::Graph::SharedPtr msg);

    /**
     * @brief Encode graph.
     * @param[in] graphIn Graph node used as graph in in the connectivity or route calculation.
     * @param[in,out] graphOut Graph out exposing `nodes`, `header`.
     */
    void EncodeGraph(const NodePtrStack& graphIn, visibility_graph_msg::msg::Graph& graphOut);

    /**
     * @brief Handle incoming save graph data and update the component state used by its processing
     *   loop.
     * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
     *   callback.
     */
    void SaveGraphCallBack(const std_msgs::msg::String::SharedPtr msg);

    /**
     * @brief Handle incoming read graph data and update the component state used by its processing
     *   loop.
     * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
     *   callback.
     */
    void ReadGraphCallBack(const std_msgs::msg::String::SharedPtr msg);

    // Service Callbacks
    /**
     * @brief Service Callbacks.
     * @param[in] req Unused by this implementation; retained by the declared interface.
     * @param[in] res Res exposing `success`, `message`.
     * @return The constant `true` required by this implementation.
     */
    bool RequestGraphService(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                            std::shared_ptr<std_srvs::srv::Trigger::Response> res);


    /**
     * @brief Visualize graph.
     * @param[in] graphIn Graph node used as graph in in the connectivity or route calculation.
     */
    void VisualizeGraph(const NodePtrStack& graphIn);

    /**
     * @brief Create nav node.
     * @param[in] str Str text used by this operation.
     * @param node_ptr Graph node used as node ptr in the connectivity or route calculation.
     */
    void CreateNavNode(std::string str, NavNodePtr& node_ptr);

    /**
     * @brief Create nav node.
     * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
     *   callback.
     * @param node_ptr Graph node used as node ptr in the connectivity or route calculation.
     */
    void CreateNavNode(const visibility_graph_msg::msg::Node& msg, NavNodePtr& node_ptr);

    /**
     * @brief Resolve message graph identities into retained node-connectivity references.
     * @param[in] idxs_map Idxs map exposing `find`.
     * @param[in] graph Graph node used as graph in the connectivity or route calculation.
     * @param[in,out] node_idxs Node idxs elements in the ordering required by the declared
     *   container type.
     * @param[in,out] connects Graph node used as connects in the connectivity or route calculation.
     */
    void AssignConnectNodes(const std::unordered_map<std::size_t, std::size_t>& idxs_map,
                            const NodePtrStack& graph,
                            std::vector<std::size_t>& node_idxs,
                            std::vector<NavNodePtr>& connects);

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
    bool IsTypeInStack(const T& elem, const std::vector<T>& T_stack) {
        if (std::find(T_stack.begin(), T_stack.end(), elem) != T_stack.end()) {
            return true;
        }
        return false;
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
     * @brief Convert graph to msg.
     * @param[in] graph Graph node used as graph in the connectivity or route calculation.
     * @param[in,out] graph_msg Graph msg exposing `header`, `robot_id`.
     */
    inline void ConvertGraphToMsg(const NodePtrStack& graph, visibility_graph_msg::msg::Graph& graph_msg) {
        graph_msg.header.frame_id = gd_params_.frame_id;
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
    
};


#endif