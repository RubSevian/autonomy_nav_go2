#pragma once

#include <Eigen/Eigenvalues>
#include <cmath>
#include <cstddef>

namespace point_lio {
// Orthogonal least squares, including planes through the origin. Do not fit a
// normal to a line or an isotropic neighborhood with no unique minimum axis.
template <std::size_t N, typename T, typename Points>
bool fitPlane(Eigen::Matrix<T, 4, 1> &out, const Points &points, T threshold) {
    static_assert(N >= 3, "a plane needs three points");
    if (points.size() < N || !std::isfinite(threshold) || threshold < 0) return false;
    Eigen::Matrix<double, 3, N> centered;
    for (std::size_t i = 0; i < N; ++i)
        centered.col(i) << points[i].x, points[i].y, points[i].z;
    if (!centered.allFinite()) return false;
    const Eigen::Vector3d center = centered.rowwise().mean();
    centered.colwise() -= center;
    const Eigen::Matrix3d scatter = centered * centered.transpose();
    if (!scatter.allFinite()) return false;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(scatter);
    if (solver.info() != Eigen::Success) return false;
    const auto &values = solver.eigenvalues();
    if (!(values[2] > 0 && values[1] - values[0] > 1.e-6 * values[2])) return false;

    Eigen::Vector3d normal = solver.eigenvectors().col(0);
    if (normal.dot(center) > 0) normal = -normal;  // Preserve the previous d >= 0 convention.
    Eigen::Matrix<T, 4, 1> plane;
    plane << normal.cast<T>(), static_cast<T>(-normal.dot(center));
    if (!plane.allFinite()) return false;
    for (std::size_t i = 0; i < N; ++i) {
        const auto &p = points[i];
        const T residual = plane[0]*p.x + plane[1]*p.y + plane[2]*p.z + plane[3];
        if (!std::isfinite(residual) || std::abs(residual) > threshold) return false;
    }
    out = plane;
    return true;
}
}  // namespace point_lio
