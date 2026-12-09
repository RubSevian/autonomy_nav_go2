/**
 * @file FOV_Checker.h
 * @brief Fov checker interfaces, state and value helpers.
 */
// Include Files
#pragma once
#include <math.h>
#include <cmath>
#include "ikd-Tree/ikd_Tree.h"
#include <Eigen/Core>
#include <algorithm>

#define eps_value 1e-6

/**
 * @brief Plane type state and value representation used by this component.
 */
struct PlaneType{
    Eigen::Vector3d p[4];
};

/**
 * @brief Fov checker state and value representation used by this component.
 */
class FOV_Checker{
public:
    /**
     * @brief Construct FOV_Checker from the supplied dependencies and initial configuration.
     */
    FOV_Checker();
    /**
     * @brief Release the resources owned by this FOV_Checker instance.
     */
    ~FOV_Checker();
    /**
     * @brief Replace the configured env.
     * @param[in] env_param Env param geometry in the coordinate system of the other supplied
     *   geometry values.
     */
    void Set_Env(BoxPointType env_param);
    /**
     * @brief Replace the configured box length.
     * @param[in] box_len_param Box len param value in the representation given by `double
     *   box_len_param`.
     */
    void Set_BoxLength(double box_len_param);
    /**
     * @brief Check fov.
     * @param[in] cur_pose Cur pose exposing `transpose`.
     * @param[in] axis Axis exposing `norm`, `transpose`.
     * @param[in] theta Theta value in the representation given by `double theta`.
     * @param[in] depth Depth value in the representation given by `double depth`.
     * @param[in,out] boxes Boxes geometry in the coordinate system of the other supplied geometry
     *   values.
     */
    void check_fov(Eigen::Vector3d cur_pose, Eigen::Vector3d axis, double theta, double depth, vector<BoxPointType> &boxes);
    /**
     * @brief Check box.
     * @param[in] cur_pose Cur pose geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] axis Axis geometry in the coordinate system of the other supplied geometry values.
     * @param[in] theta Theta value in the representation given by `double theta`.
     * @param[in] depth Depth value in the representation given by `double depth`.
     * @param[in] box Box exposing `vertex_min`, `vertex_max`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool check_box(Eigen::Vector3d cur_pose, Eigen::Vector3d axis, double theta, double depth, const BoxPointType box);
    /**
     * @brief Check line.
     * @param[in] cur_pose Cur pose geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] axis Callable invoked by this operation for axis.
     * @param[in] theta Theta value in the representation given by `double theta`.
     * @param[in] depth Depth value in the representation given by `double depth`.
     * @param[in] line_p Line p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] line_vec Callable invoked by this operation for line vec.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool check_line(Eigen::Vector3d cur_pose, Eigen::Vector3d axis, double theta, double depth, Eigen::Vector3d line_p, Eigen::Vector3d line_vec);
    /**
     * @brief Check surface.
     * @param[in] cur_pose Cur pose geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] axis Axis exposing `dot`.
     * @param[in] theta Theta value in the representation given by `double theta`.
     * @param[in] depth Depth value in the representation given by `double depth`.
     * @param[in] plane Plane exposing `p`.
     * @return Current `s` value.
     */
    bool check_surface(Eigen::Vector3d cur_pose, Eigen::Vector3d axis,  double theta, double depth, PlaneType plane);
    /**
     * @brief Check point.
     * @param[in] cur_pose Cur pose geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] axis Axis geometry in the coordinate system of the other supplied geometry values.
     * @param[in] theta Theta value in the representation given by `double theta`.
     * @param[in] depth Depth value in the representation given by `double depth`.
     * @param[in] point Point geometry in the coordinate system of the other supplied geometry
     *   values.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool check_point(Eigen::Vector3d cur_pose, Eigen::Vector3d axis, double theta, double depth, Eigen::Vector3d point);
    /**
     * @brief Check box in env.
     * @param[in] box Box exposing `vertex_min`, `vertex_max`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool check_box_in_env(BoxPointType box);    
private:
    BoxPointType env;
    double box_length;
    FILE *fp;

};

