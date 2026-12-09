/**
 * @file node_struct.h
 * @brief Node struct interfaces, state and value helpers.
 */
#ifndef NODE_STRUCT_H
#define NODE_STRUCT_H

#include "point_struct.h"
#include <unordered_set>

/**
 * @brief Node type states and diagnostic values.
 */
enum NodeType {
    NOT_DEFINED = 0,
    GROUND      = 1,
    AIR         = 2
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

typedef std::pair<Point3D, Point3D> PointPair;

namespace LiDARMODEL {
    /* array resolution: 1 degree */
    static const int kHorizontalFOV = 360;  
    static const int kVerticalFOV = 31; 
    static const float kAngleResX = 0.2;
    static const float kAngleResY = 2.0;    
} // NODEPARAMS

/**
 * @brief Polygon state and value representation used by this component.
 */
struct Polygon
{
  Polygon() = default;
  std::size_t N;
  std::vector<Point3D> vertices;
  bool is_robot_inside;
  bool is_pillar;
  float perimeter;
};

typedef std::shared_ptr<Polygon> PolygonPtr;
typedef std::vector<PolygonPtr> PolygonStack;

/**
 * @brief Ct node state and value representation used by this component.
 */
struct CTNode
{
    CTNode() = default;
    Point3D position;
    bool is_global_match;
    bool is_contour_necessary;
    bool is_ground_associate;
    std::size_t nav_node_id;
    NodeFreeDirect free_direct;

    PointPair surf_dirs;
    PolygonPtr poly_ptr;
    std::shared_ptr<CTNode> front;
    std::shared_ptr<CTNode> back;

    std::vector<std::shared_ptr<CTNode>> connect_nodes;
};

typedef std::shared_ptr<CTNode> CTNodePtr;
typedef std::vector<CTNodePtr> CTNodeStack;

/**
 * @brief Nav node state and value representation used by this component.
 */
struct NavNode
{
    NavNode() = default;
    std::size_t id;
    Point3D position;
    PointPair surf_dirs;
    std::deque<Point3D> pos_filter_vec;
    std::deque<PointPair> surf_dirs_vec;
    CTNodePtr ctnode;
    bool is_active;
    bool is_block_frontier;
    bool is_contour_match;
    bool is_odom;
    bool is_goal;
    bool is_near_nodes;
    bool is_wide_near;
    bool is_merged;
    bool is_covered;
    bool is_frontier;
    bool is_finalized;
    bool is_navpoint;
    bool is_boundary;
    int  clear_dumper_count;
    std::deque<int> frontier_votes;
    std::unordered_set<std::size_t> invalid_boundary;
    std::vector<std::shared_ptr<NavNode>> connect_nodes;
    std::vector<std::shared_ptr<NavNode>> poly_connects;
    std::vector<std::shared_ptr<NavNode>> contour_connects;
    std::unordered_map<std::size_t, std::deque<int>> contour_votes;
    std::unordered_map<std::size_t, std::deque<int>> edge_votes;
    std::vector<std::shared_ptr<NavNode>> potential_contours;
    std::vector<std::shared_ptr<NavNode>> potential_edges;
    std::vector<std::shared_ptr<NavNode>> trajectory_connects;
    std::unordered_map<std::size_t, std::size_t> trajectory_votes;
    std::unordered_map<std::size_t, std::size_t> terrain_votes;
    NodeType node_type; 
    NodeFreeDirect free_direct;
    // planner members
    bool is_block_to_goal;
    bool is_traversable;
    bool is_free_traversable;
    float gscore, fgscore;
    std::shared_ptr<NavNode> parent;
    std::shared_ptr<NavNode> free_parent;
    
};

typedef std::shared_ptr<NavNode> NavNodePtr;
typedef std::pair<NavNodePtr, NavNodePtr> NavEdge;

/**
 * @brief Nodeptr equal state and value representation used by this component.
 */
struct nodeptr_equal
{
  /**
   * @brief Evaluate the comparison or hash functor for the supplied values.
   * @param[in] n1 N1 exposing `id`.
   * @param[in] n2 N2 exposing `id`.
   * @return The result of `n1->id == n2->id`.
   */
  bool operator()(const NavNodePtr& n1, const NavNodePtr& n2) const
  {
    return n1->id == n2->id;
  }
};

/**
 * @brief Navedge hash state and value representation used by this component.
 */
struct navedge_hash
{
  /**
   * @brief Evaluate the comparison or hash functor for the supplied values.
   * @param[in] nav_edge Nav edge exposing `first`, `second`.
   * @return The `std::size_t` result computed from the accepted input values.
   */
  std::size_t operator() (const NavEdge& nav_edge) const
  {
    return boost::hash<std::pair<std::size_t, std::size_t>>()({nav_edge.first->id, nav_edge.second->id});
  }
};

/**
 * @brief Nodeptr hash state and value representation used by this component.
 */
struct nodeptr_hash
{
  /**
   * @brief Evaluate the comparison or hash functor for the supplied values.
   * @param[in] n_ptr N ptr exposing `id`.
   * @return The result of `std::hash<std::size_t>()(n_ptr->id)`.
   */
  std::size_t operator() (const NavNodePtr& n_ptr) const
  {
    return std::hash<std::size_t>()(n_ptr->id);
  }
};

/**
 * @brief Nodeptr gcomp state and value representation used by this component.
 */
struct nodeptr_gcomp
{
  /**
   * @brief Evaluate the comparison or hash functor for the supplied values.
   * @param[in] n1 N1 exposing `gscore`.
   * @param[in] n2 N2 exposing `gscore`.
   * @return The result of `n1->gscore > n2->gscore`.
   */
  bool operator()(const NavNodePtr& n1, const NavNodePtr& n2) const
  {
    return n1->gscore > n2->gscore;
  }
};

/**
 * @brief Nodeptr fgcomp state and value representation used by this component.
 */
struct nodeptr_fgcomp
{
  /**
   * @brief Evaluate the comparison or hash functor for the supplied values.
   * @param[in] n1 N1 exposing `fgscore`.
   * @param[in] n2 N2 exposing `fgscore`.
   * @return The result of `n1->fgscore > n2->fgscore`.
   */
  bool operator()(const NavNodePtr& n1, const NavNodePtr& n2) const
  {
    return n1->fgscore > n2->fgscore;
  }
};

/**
 * @brief Nodeptr icomp state and value representation used by this component.
 */
struct nodeptr_icomp
{
  /**
   * @brief Evaluate the comparison or hash functor for the supplied values.
   * @param[in] n1 N1 exposing `position`.
   * @param[in] n2 N2 exposing `position`.
   * @return The result of `n1->position.intensity < n2->position.intensity`.
   */
  bool operator()(const NavNodePtr& n1, const NavNodePtr& n2) const
  {
    return n1->position.intensity < n2->position.intensity;
  }
};

#endif
