/**
 * @file Estimator.h
 * @brief Estimator interfaces, state and value helpers.
 */
#ifndef Estimator_H
#define Estimator_H

#include <../include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp>
#include "common_lib.h"
#include "parameters.h"
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <ikd-Tree/ikd_Tree.h>
#include <pcl/io/pcd_io.h>

extern PointCloudXYZI::Ptr normvec; //(new PointCloudXYZI(100000, 1));
extern std::vector<int> time_seq;
extern PointCloudXYZI::Ptr feats_down_body; 
extern PointCloudXYZI::Ptr feats_down_world; 
extern std::vector<V3D> pbody_list;
extern std::vector<PointVector> Nearest_Points; 
extern KD_TREE<PointType> ikdtree;
extern std::vector<float> pointSearchSqDis;
extern bool point_selected_surf[100000]; // = {0};
extern std::vector<M3D> crossmat_list;
extern int effct_feat_num;
extern int k;
extern int idx;
extern V3D angvel_avr, acc_avr;

extern V3D Lidar_T_wrt_IMU; //(Zero3d);
extern M3D Lidar_R_wrt_IMU; //(Eye3d);

typedef MTK::vect<3, double> vect3;
typedef MTK::SO3<double> SO3;
typedef MTK::S2<double, 98090, 10000, 1> S2; 
typedef MTK::vect<1, double> vect1;
typedef MTK::vect<2, double> vect2;

MTK_BUILD_MANIFOLD(state_input,
((vect3, pos))
((SO3, rot))
((SO3, offset_R_L_I))
((vect3, offset_T_L_I))
((vect3, vel))
((vect3, bg))
((vect3, ba))
((vect3, gravity))
);

MTK_BUILD_MANIFOLD(state_output,
((vect3, pos))
((SO3, rot))
((SO3, offset_R_L_I))
((vect3, offset_T_L_I))
((vect3, vel))
((vect3, omg))
((vect3, acc))
((vect3, gravity))
((vect3, bg))
((vect3, ba))
);

MTK_BUILD_MANIFOLD(input_ikfom,
((vect3, acc))
((vect3, gyro))
);

MTK_BUILD_MANIFOLD(process_noise_input,
((vect3, ng))
((vect3, na))
((vect3, nbg))
((vect3, nba))
);

MTK_BUILD_MANIFOLD(process_noise_output,
((vect3, vel))
((vect3, ng))
((vect3, na))
((vect3, nbg))
((vect3, nba))
);

extern esekfom::esekf<state_input, 24, input_ikfom> kf_input;
extern esekfom::esekf<state_output, 30, input_ikfom> kf_output;
extern state_input state_in;
extern state_output state_out;
extern input_ikfom input_in;

/**
 * @brief Build the input-state process-noise covariance from configured sensor-noise values.
 * @return The 24x24 input-state process-noise covariance.
 */
Eigen::Matrix<double, 24, 24> process_noise_cov_input();

/**
 * @brief Build the output-state process-noise covariance from configured sensor-noise values.
 * @return The 30x30 output-state process-noise covariance.
 */
Eigen::Matrix<double, 30, 30> process_noise_cov_output();

//double L_offset_to_I[3] = {0.04165, 0.02326, -0.0284}; // Avia 
//vect3 Lidar_offset_to_IMU(L_offset_to_I, 3);
/**
 * @brief Compute the 24-dimensional input-state time derivative from velocity, bias-corrected IMU
 *   and gravity.
 * @param s Current input-state estimate read to evaluate dynamics, Jacobians or measurement
 *   residuals.
 * @param[in] in IMU acceleration and angular-rate input used by the selected process model.
 * @return The 24x1 input-state time derivative in the filter state ordering.
 */
Eigen::Matrix<double, 24, 1> get_f_input(state_input &s, const input_ikfom &in);

/**
 * @brief Compute the 30-dimensional output-state time derivative from velocity, angular rate,
 *   acceleration and gravity.
 * @param s Current output-state estimate read to evaluate dynamics, Jacobians or measurement
 *   residuals.
 * @param[in] in Unused by this implementation; retained by the declared interface.
 * @return The 30x1 output-state time derivative in the filter state ordering.
 */
Eigen::Matrix<double, 30, 1> get_f_output(state_output &s, const input_ikfom &in);

/**
 * @brief Evaluate the input-state process Jacobian used by the filter prediction step.
 * @param s Current input-state estimate read to evaluate dynamics, Jacobians or measurement
 *   residuals.
 * @param[in] in IMU acceleration and angular-rate input used by the selected process model.
 * @return Current `cov` value.
 */
Eigen::Matrix<double, 24, 24> df_dx_input(state_input &s, const input_ikfom &in);

// Eigen::Matrix<double, 24, 12> df_dw_input(state_input &s, const input_ikfom &in);

/**
 * @brief Build the output-state process Jacobian coupling rotation, acceleration, velocity, bias
 *   and gravity.
 * @param s Current output-state estimate read to evaluate dynamics, Jacobians or measurement
 *   residuals.
 * @param[in] in Unused by this implementation; retained by the declared interface.
 * @return Current `cov` value.
 */
Eigen::Matrix<double, 30, 30> df_dx_output(state_output &s, const input_ikfom &in);

// Eigen::Matrix<double, 30, 15> df_dw_output(state_output &s);

/**
 * @brief Convert the estimator SO3 orientation to its exported Euler-angle representation.
 * @param[in] orient Orient exposing `coeffs`.
 * @return Current `euler_ang` value.
 */
vect3 SO3ToEuler(const SO3 &orient);

/**
 * @brief Populate the input-state LiDAR measurement model and its current correspondence residuals.
 * @param s Current input-state estimate read to evaluate dynamics, Jacobians or measurement
 *   residuals.
 * @param[in,out] ekfom_data Filter-owned shared measurement buffer populated with residuals,
 *   Jacobians and validation flags.
 */
void h_model_input(state_input &s, esekfom::dyn_share_modified<double> &ekfom_data);

/**
 * @brief Populate the output-state LiDAR measurement model and its current correspondence
 *   residuals.
 * @param s Current output-state estimate read to evaluate dynamics, Jacobians or measurement
 *   residuals.
 * @param[in,out] ekfom_data Filter-owned shared measurement buffer populated with residuals,
 *   Jacobians and validation flags.
 */
void h_model_output(state_output &s, esekfom::dyn_share_modified<double> &ekfom_data);

/**
 * @brief Populate the output-state IMU measurement model.
 * @param s Current output-state estimate read to evaluate dynamics, Jacobians or measurement
 *   residuals.
 * @param[in,out] ekfom_data Filter-owned shared measurement buffer populated with residuals,
 *   Jacobians and validation flags.
 */
void h_model_IMU_output(state_output &s, esekfom::dyn_share_modified<double> &ekfom_data);

/**
 * @brief Transform one body-frame point into the estimator world frame.
 * @param[in] pi Input point in the estimator body/LiDAR frame.
 * @param[out] po Output world-frame point; its intensity is copied from the input point.
 */
void pointBodyToWorld(PointType const * const pi, PointType * const po);

/**
 * @brief Compare the retained point acquisition times for ordered cloud processing.
 * @param x X exposing `curvature`.
 * @param y Y exposing `curvature`.
 * @return The result of `(x.curvature < y.curvature)`.
 */
const bool time_list(PointType &x, PointType &y); // {return (x.curvature < y.curvature);};

#endif