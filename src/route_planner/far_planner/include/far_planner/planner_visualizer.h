/**
 * @file planner_visualizer.h
 * @brief Planner visualizer interfaces, state and value helpers.
 */
#ifndef PLANNER_VISUALIZER_H
#define PLANNER_VISUALIZER_H

#include "utility.h"
#include "contour_graph.h"
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

typedef visualization_msgs::msg::Marker Marker;
typedef visualization_msgs::msg::MarkerArray MarkerArray;

// create hash for Marker
/**
 * @brief Marker hash state and value representation used by this component.
 */
struct MarkerHash {
    /**
     * @brief Evaluate the comparison or hash functor for the supplied values.
     * @param[in] marker Marker exposing `type`, `ns`, `id`.
     * @return Current `seed` value.
     */
    std::size_t operator()(const Marker& marker) const {
        std::size_t seed = 0;
        boost::hash_combine(seed, marker.type);
        boost::hash_combine(seed, marker.ns);
        boost::hash_combine(seed, marker.id);
        return seed;
    }
};

/**
 * @brief Viz color states and diagnostic values.
 */
enum VizColor {
    RED     = 0,
    ORANGE  = 1,
    BLACK   = 2,
    YELLOW  = 3,
    BLUE    = 4,
    GREEN   = 5,
    EMERALD = 6,
    WHITE   = 7,
    MAGNA   = 8,
    PURPLE  = 9
};

/**
 * @brief ROS visualization of graph, contour, route and terrain-planning evidence.
 */
class DPVisualizer {
private:
    rclcpp::Node::SharedPtr nh_;
    // Utility Cloud 
    PointCloudPtr point_cloud_ptr_;
    // rviz publisher 
    rclcpp::Publisher<Marker>::SharedPtr viz_path_pub_;
    rclcpp::Publisher<MarkerArray>::SharedPtr viz_node_pub_, viz_graph_pub_, viz_poly_pub_, viz_contour_pub_, viz_map_pub_, viz_view_extend;

    // marker set for nodes visualization based on MarkerHash
    std::unordered_set<Marker, MarkerHash> marker_set_;
public:
    DPVisualizer() = default;
    ~DPVisualizer() = default;

    /**
     * @brief Initialize configured component state and its middleware or geometry dependencies.
     * @param[in] nh ROS node handle used to create the component interfaces and load its
     *   parameters.
     */
    void Init(const rclcpp::Node::SharedPtr nh);

    /**
     * @brief Publish visualization markers for the supplied navigation nodes.
     * @param[in] node_stack Graph node used as node stack in the connectivity or route calculation.
     * @param[in] ns Ns text used by this operation.
     * @param[in] color Color value in the representation given by `const VizColor& color`.
     * @param[in] scale Scale value in the representation given by `const float scale`.
     * @param[in] alpha Alpha value in the representation given by `const float alpha`.
     */
    void VizNodes(const NodePtrStack& node_stack, 
                  const std::string& ns,
                  const VizColor& color,
                  const float scale=0.75f,
                  const float alpha=0.75f);

    /**
     * @brief Publish the retained global obstacle-polygon visualization.
     * @param[in] contour_pairs Contour pairs geometry in the coordinate system of the other
     *   supplied geometry values.
     * @param[in] unmatched_pairs Unmatched pairs geometry in the coordinate system of the other
     *   supplied geometry values.
     */
    void VizGlobalPolygons(const std::vector<PointPair>& contour_pairs, 
                           const std::vector<PointPair>& unmatched_pairs);

    /**
     * @brief Visualize the original and extended navigation viewpoint.
     * @param[in] ori_nav_ptr Ori nav ptr exposing `position`.
     * @param[in] extend_point Extend point geometry in the coordinate system of the other supplied
     *   geometry values.
     */
    void VizViewpointExtend(const NavNodePtr& ori_nav_ptr, const Point3D& extend_point);

    // True for non-attempts path
    /**
     * @brief True for non-attempts path.
     * @param[in] global_path Graph node used as global path in the connectivity or route
     *   calculation.
     * @param[in] is_free_nav Whether is free nav is selected for this operation.
     */
    void VizPath(const NodePtrStack& global_path, const bool& is_free_nav=false);
    // Remove only goal/route markers; graph and map visualization remains live.
    /**
     * @brief Remove only goal/route markers; graph and map visualization remains live.
     */
    void ClearNavigationVisuals();

    /**
     * @brief Publish occupied and neighboring map-cell visualizations.
     * @param[in] neighbor_centers Neighbor centers geometry in the coordinate system of the other
     *   supplied geometry values.
     * @param[in] occupancy_centers Occupancy centers geometry in the coordinate system of the other
     *   supplied geometry values.
     * @param[in] ceil_length Ceil length value in the representation given by `const float&
     *   ceil_length`.
     * @param[in] ceil_height Ceil height value in the representation given by `const float&
     *   ceil_height`.
     */
    void VizMapGrids(const PointStack& neighbor_centers, 
                     const PointStack& occupancy_centers,
                     const float& ceil_length,
                     const float& ceil_height);

    /**
     * @brief Publish contour nodes and their retained connectivity for inspection.
     * @param[in] contour_graph Graph node used as contour graph in the connectivity or route
     *   calculation.
     */
    void VizContourGraph(const CTNodeStack& contour_graph);

    /**
     * @brief Publish the supplied Cartesian point as a visualization marker.
     * @param[in] point Point exposing `x`, `y`, `z`.
     * @param[in] ns Ns text used by this operation.
     * @param[in] color Color value in the representation given by `const VizColor& color`.
     * @param[in] scale Scale value in the representation given by `const float scale`.
     * @param[in] alpha Alpha value in the representation given by `const float alpha`.
     */
    void VizPoint3D(const Point3D& point, 
                    const std::string& ns,
                    const VizColor& color,
                    const float scale=1.0f,
                    const float alpha=0.9f);

    /**
     * @brief Publish the navigation graph and its retained edges.
     * @param[in] graph Graph node used as graph in the connectivity or route calculation.
     */
    void VizGraph(const NodePtrStack& graph);

    /**
     * @brief Publish a point-cloud visualization through the supplied publisher.
     * @param[in] viz_pub Viz pub exposing `publish`.
     * @param[in] pc Pc geometry in the coordinate system of the other supplied geometry values.
     */
    void VizPointCloud(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr viz_pub, 
                       const PointCloudPtr& pc);

    /**
     * @brief Publish the accumulated node visualization markers.
     */
    inline void PubNodesVisualization() {
        MarkerArray marker_array;
        for (auto& marker : marker_set_) {
            marker_array.markers.push_back(marker);
        }
        viz_node_pub_->publish(marker_array);
        marker_set_.clear();
    }

    /**
     * @brief Replace the configured marker.
     * @param[in] nh ROS node handle used to create the component interfaces and load its
     *   parameters.
     * @param[in] color Color value in the representation given by `const VizColor& color`.
     * @param[in] ns Ns text used by this operation.
     * @param[in] scale Scale exposing `x`, `y`, `z`.
     * @param[in] alpha Alpha value in the representation given by `const float& alpha`.
     * @param[in,out] scan_marker Scan marker exposing `header`, `id`, `ns`, `action`, `scale`.
     * @param[in] scale_ratio Scale ratio value in the representation given by `const float&
     *   scale_ratio`.
     */
    static void SetMarker(const rclcpp::Node::SharedPtr nh,
                          const VizColor& color, 
                          const std::string& ns,
                          const float& scale, 
                          const float& alpha, 
                          Marker& scan_marker,
                          const float& scale_ratio=FARUtil::kVizRatio);

    /**
     * @brief Replace the configured color.
     * @param[in] color Color value checked against `VizColor`.
     * @param[in] alpha Alpha value in the representation given by `const float& alpha`.
     * @param[in,out] scan_marker Scan marker exposing `color`.
     */
    static void SetColor(const VizColor& color, const float& alpha, Marker& scan_marker);

};

#endif