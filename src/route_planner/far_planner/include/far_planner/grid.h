#ifndef GRID_UTIL_H
#define GRID_UTIL_H

/**
 * @file grid.h
 * @author Chao Cao (ccao1@andrew.cmu.edu)
 * @brief Class that implements a 3D grid
 * @version 0.1
 * @date 2021-01-26
 *
 * @copyright Copyright (c) 2021
 *
 */
#pragma once

#include <cfloat>
#include <vector>
#include <Eigen/Core>
#include <algorithm>

namespace grid_ns
{
/**
 * @brief Three-dimensional indexed cell storage with Cartesian-coordinate conversion helpers.
 */
template <typename _T>
class Grid
{
public:
  /**
   * @brief Construct Grid from the supplied dependencies and initial configuration.
   * @param[in] size Size exposing `x`, `y`, `z`.
   * @param[in] init_value Init value value in the representation given by `_T init_value`.
   * @param[in] origin Origin geometry in the coordinate system of the other supplied geometry
   *   values.
   * @param[in] resolution Resolution geometry in the coordinate system of the other supplied
   *   geometry values.
   * @param[in] dimension Dimension value in the representation given by `int dimension`.
   */
  explicit Grid(const Eigen::Vector3i& size, _T init_value, const Eigen::Vector3d& origin = Eigen::Vector3d(0, 0, 0),
                const Eigen::Vector3d& resolution = Eigen::Vector3d(1, 1, 1), int dimension = 3)
  {
    // MY_ASSERT(size.x() > 0);
    // MY_ASSERT(size.y() > 0);
    // MY_ASSERT(size.z() > 0);

    origin_ = origin;
    size_ = size;
    resolution_ = resolution;
    dimension_ = dimension;

    for (int i = 0; i < dimension_; i++)
    {
      resolution_inv_(i) = 1.0 / resolution_(i);
    }
    cell_number_ = size_.x() * size_.y() * size_.z();
    cells_.resize(cell_number_), subs_.resize(cell_number_);
    for (int i = 0; i < cell_number_; i++)
    {
      cells_[i] = init_value;
      subs_[i] = ind2sub_(i);
    }
  }

  virtual ~Grid() = default;

  /**
   * @brief Read get cell number from the current stored state.
   * @return Current `cell_number_` value.
   */
  int GetCellNumber() const
  {
    return cell_number_;
  }

  /**
   * @brief Read get size from the current stored state.
   * @return Current `size_` value.
   */
  Eigen::Vector3i GetSize() const
  {
    return size_;
  }

  /**
   * @brief Read get origin from the current stored state.
   * @return Current `origin_` value.
   */
  Eigen::Vector3d GetOrigin() const
  {
    return origin_;
  }

  /**
   * @brief Replace the configured origin.
   * @param[in] origin Origin geometry in the coordinate system of the other supplied geometry
   *   values.
   */
  void SetOrigin(const Eigen::Vector3d& origin)
  {
    origin_ = origin;
  }

  /**
   * @brief Reset every stored grid cell to the supplied initial value.
   * @param[in] init_value Init value value in the representation given by `const _T& init_value`.
   */
  void ReInitGrid(const _T& init_value) 
  {
    std::fill(cells_.begin(), cells_.end(), init_value);
  }

  /**
   * @brief Replace the configured resolution.
   * @param[in] resolution Callable invoked by this operation for resolution.
   */
  void SetResolution(const Eigen::Vector3d& resolution)
  {
    resolution_ = resolution;
    for (int i = 0; i < dimension_; i++)
    {
      resolution_inv_(i) = 1.0 / resolution(i);
    }
  }

  /**
   * @brief Read get resolution from the current stored state.
   * @return Current `resolution_` value.
   */
  Eigen::Vector3d GetResolution() const
  {
    return resolution_;
  }

  /**
   * @brief Read get resolution inv from the current stored state.
   * @return Current `resolution_inv_` value.
   */
  Eigen::Vector3d GetResolutionInv() const
  {
    return resolution_inv_;
  }

  /**
   * @brief Check whether the supplied grid coordinates lie inside the allocated dimensions.
   * @param[in] x X value in the representation given by `int x`.
   * @param[in] y Y value in the representation given by `int y`.
   * @param[in] z Z value in the representation given by `int z`.
   * @return The result of `InRange(Eigen::Vector3i(x, y, z))`.
   */
  bool InRange(int x, int y, int z) const
  {
    return InRange(Eigen::Vector3i(x, y, z));
  }

  /**
   * @brief Check whether the supplied grid coordinates lie inside the allocated dimensions.
   * @param[in] sub Callable invoked by this operation for sub.
   * @return Current `in_range` value.
   */
  bool InRange(const Eigen::Vector3i& sub) const
  {
    bool in_range = true;
    for (int i = 0; i < dimension_; i++)
    {
      in_range &= sub(i) >= 0 && sub(i) < size_(i);
    }
    return in_range;
  }

  /**
   * @brief Check whether the supplied grid coordinates lie inside the allocated dimensions.
   * @param[in] ind Ind value checked against `cell_number_`.
   * @return The result of `ind >= 0 && ind < cell_number_`.
   */
  bool InRange(int ind) const
  {
    return ind >= 0 && ind < cell_number_;
  }

  /**
   * @brief Convert a flat grid index into integer three-dimensional subscripts.
   * @param[in] ind Ind value in the representation given by `int ind`.
   * @return The result of `subs_[ind]`.
   */
  Eigen::Vector3i Ind2Sub(int ind) const
  {
    // MY_ASSERT(InRange(ind));
    return subs_[ind];
  }

  /**
   * @brief Convert integer grid coordinates into the flat storage index.
   * @param[in] x Callable invoked by this operation for x.
   * @param[in] y Callable invoked by this operation for y.
   * @param[in] z Z value in the representation given by `int z`.
   * @return The result of `x + (y * size_.x()) + (z * size_.x() * size_.y())`.
   */
  int Sub2Ind(int x, int y, int z) const
  {
    return x + (y * size_.x()) + (z * size_.x() * size_.y());
  }

  /**
   * @brief Convert integer grid coordinates into the flat storage index.
   * @param[in] sub Sub exposing `x`, `y`, `z`.
   * @return The result of `Sub2Ind(sub.x(), sub.y(), sub.z())`.
   */
  int Sub2Ind(const Eigen::Vector3i& sub) const
  {
    // MY_ASSERT(InRange(sub));
    return Sub2Ind(sub.x(), sub.y(), sub.z());
  }

  /**
   * @brief Convert integer grid coordinates into the corresponding Cartesian position.
   * @param[in] x X value in the representation given by `int x`.
   * @param[in] y Y value in the representation given by `int y`.
   * @param[in] z Z value in the representation given by `int z`.
   * @return The result of `Sub2Pos(Eigen::Vector3i(x, y, z))`.
   */
  Eigen::Vector3d Sub2Pos(int x, int y, int z) const
  {
    return Sub2Pos(Eigen::Vector3i(x, y, z));
  }

  /**
   * @brief Convert integer grid coordinates into the corresponding Cartesian position.
   * @param[in] sub Callable invoked by this operation for sub.
   * @return Current `pos` value.
   */
  Eigen::Vector3d Sub2Pos(const Eigen::Vector3i& sub) const
  {
    Eigen::Vector3d pos(0, 0, 0);
    for (int i = 0; i < dimension_; i++)
    {
      pos(i) = origin_(i) + sub(i) * resolution_(i) + resolution_(i) / 2.0;
    }
    return pos;
  }

  /**
   * @brief Convert a flat grid index into its Cartesian cell position.
   * @param[in] ind Ind value in the representation given by `int ind`.
   * @return The result of `Sub2Pos(Ind2Sub(ind))`.
   */
  Eigen::Vector3d Ind2Pos(int ind) const
  {
    // MY_ASSERT(InRange(ind));
    return Sub2Pos(Ind2Sub(ind));
  }

  /**
   * @brief Convert a Cartesian position into integer grid subscripts.
   * @param[in] x X value in the representation given by `double x`.
   * @param[in] y Y value in the representation given by `double y`.
   * @param[in] z Z value in the representation given by `double z`.
   * @return The result of `Pos2Sub(Eigen::Vector3d(x, y, z))`.
   */
  Eigen::Vector3i Pos2Sub(double x, double y, double z) const
  {
    return Pos2Sub(Eigen::Vector3d(x, y, z));
  }

  /**
   * @brief Convert a Cartesian position into integer grid subscripts.
   * @param[in] pos Callable invoked by this operation for pos.
   * @return Current `sub` value.
   */
  Eigen::Vector3i Pos2Sub(const Eigen::Vector3d& pos) const
  {
    Eigen::Vector3i sub(0, 0, 0);
    for (int i = 0; i < dimension_; i++)
    {
      sub(i) = pos(i) - origin_(i) > -1e-7 ? static_cast<int>((pos(i) - origin_(i)) * resolution_inv_(i)) : -1;
    }
    return sub;
  }

  /**
   * @brief Convert a Cartesian position into the corresponding flat grid index.
   * @param[in] pos Pos geometry in the coordinate system of the other supplied geometry values.
   * @return The result of `Sub2Ind(Pos2Sub(pos))`.
   */
  int Pos2Ind(const Eigen::Vector3d& pos) const
  {
    return Sub2Ind(Pos2Sub(pos));
  }

  /**
   * @brief Read the current cell.
   * @param[in] x X value in the representation given by `int x`.
   * @param[in] y Y value in the representation given by `int y`.
   * @param[in] z Z value in the representation given by `int z`.
   * @return The result of `GetCell(Eigen::Vector3i(x, y, z))`.
   */
  _T& GetCell(int x, int y, int z)
  {
    return GetCell(Eigen::Vector3i(x, y, z));
  }

  /**
   * @brief Read the current cell.
   * @param[in] sub Sub geometry in the coordinate system of the other supplied geometry values.
   * @return The result of `cells_[index]`.
   */
  _T& GetCell(const Eigen::Vector3i& sub)
  {
    // MY_ASSERT(InRange(sub));
    int index = Sub2Ind(sub);
    return cells_[index];
  }

  /**
   * @brief Read the current cell.
   * @param[in] index Index selecting the element addressed by this operation; bounds are checked
   *   where implemented.
   * @return The result of `cells_[index]`.
   */
  _T& GetCell(int index)
  {
    // MY_ASSERT(InRange(index));
    return cells_[index];
  }

  /**
   * @brief Read the current cell value.
   * @param[in] x X value in the representation given by `int x`.
   * @param[in] y Y value in the representation given by `int y`.
   * @param[in] z Z value in the representation given by `int z`.
   * @return The result of `cells_[index]`.
   */
  _T GetCellValue(int x, int y, int z) const
  {
    int index = Sub2Ind(x, y, z);
    return cells_[index];
  }

  /**
   * @brief Read the current cell value.
   * @param[in] sub Sub exposing `x`, `y`, `z`.
   * @return The result of `GetCellValue(sub.x(), sub.y(), sub.z())`.
   */
  _T GetCellValue(const Eigen::Vector3i& sub) const
  {
    // MY_ASSERT(InRange(sub));
    return GetCellValue(sub.x(), sub.y(), sub.z());
  }

  /**
   * @brief Read the current cell value.
   * @param[in] index Index selecting the element addressed by this operation; bounds are checked
   *   where implemented.
   * @return The result of `cells_[index]`.
   */
  _T GetCellValue(int index) const
  {
    // MY_ASSERT(InRange(index));
    return cells_[index];
  }

  /**
   * @brief Replace the configured cell value.
   * @param[in] x X value in the representation given by `int x`.
   * @param[in] y Y value in the representation given by `int y`.
   * @param[in] z Z value in the representation given by `int z`.
   * @param[in] value Value value in the representation given by `_T value`.
   */
  void SetCellValue(int x, int y, int z, _T value)
  {
    int index = Sub2Ind(x, y, z);
    cells_[index] = value;
  }

  /**
   * @brief Replace the configured cell value.
   * @param[in] sub Sub exposing `x`, `y`, `z`.
   * @param[in] value Value value in the representation given by `_T value`.
   */
  void SetCellValue(const Eigen::Vector3i& sub, _T value)
  {
    // MY_ASSERT(InRange(sub));
    SetCellValue(sub.x(), sub.y(), sub.z(), value);
  }

  /**
   * @brief Replace the configured cell value.
   * @param[in] index Index selecting the element addressed by this operation; bounds are checked
   *   where implemented.
   * @param[in] value Value value in the representation given by `const _T& value`.
   */
  void SetCellValue(int index, const _T& value)
  {
    // MY_ASSERT(InRange(index));
    cells_[index] = value;
  }

  /**
   * @brief Enumerate grid cells intersected by the segment between two grid coordinates.
   * @param[in] start_sub Start sub exposing `x`, `y`, `z`.
   * @param[in] end_sub End sub geometry in the coordinate system of the other supplied geometry
   *   values.
   * @param[in,out] subs Subs geometry in the coordinate system of the other supplied geometry
   *   values.
   */
  void RayTraceSubs(const Eigen::Vector3i& start_sub, 
                    const Eigen::Vector3i& end_sub,
                    std::vector<Eigen::Vector3i>& subs)
  {
    subs.clear();
    const Eigen::Vector3i diff_sub = end_sub - start_sub;
    const double max_dist = diff_sub.squaredNorm();
    const int step_x = signum(diff_sub.x());
    const int step_y = signum(diff_sub.y());
    const int step_z = signum(diff_sub.z());
    const double t_delta_x = step_x == 0 ? DBL_MAX : (double)step_x / (double)diff_sub.x();
    const double t_delta_y = step_y == 0 ? DBL_MAX : (double)step_y / (double)diff_sub.y();
    const double t_delta_z = step_z == 0 ? DBL_MAX : (double)step_z / (double)diff_sub.z();


    double t_max_x = step_x == 0 ? DBL_MAX : intbound(start_sub.x(), diff_sub.x());
    double t_max_y = step_y == 0 ? DBL_MAX : intbound(start_sub.y(), diff_sub.y());
    double t_max_z = step_z == 0 ? DBL_MAX : intbound(start_sub.z(), diff_sub.z());
    double dist = 0;
    Eigen::Vector3i cur_sub = start_sub;

    while (InRange(cur_sub)) {
      subs.push_back(cur_sub);
      dist = (cur_sub - start_sub).squaredNorm();
      if (cur_sub == end_sub || dist > max_dist)
      {
        return;
      }
      if (t_max_x < t_max_y)
      {
        if (t_max_x < t_max_z)
        {
          cur_sub.x() += step_x;
          t_max_x += t_delta_x;
        }
        else
        {
          cur_sub.z() += step_z;
          t_max_z += t_delta_z;
        }
      }
      else
      {
        if (t_max_y < t_max_z)
        {
          cur_sub.y() += step_y;
          t_max_y += t_delta_y;
        }
        else
        {
          cur_sub.z() += step_z;
          t_max_z += t_delta_z;
        }
      }
    }
  }

private:
  Eigen::Vector3d origin_;
  Eigen::Vector3i size_;
  Eigen::Vector3d resolution_;
  Eigen::Vector3d resolution_inv_;
  std::vector<_T> cells_;
  std::vector<Eigen::Vector3i> subs_;
  int cell_number_;
  int dimension_;

  /**
   * @brief Convert a flat grid index into the internal grid subscript ordering.
   * @param[in] ind Ind value in the representation given by `int ind`.
   * @return Current `sub` value.
   */
  Eigen::Vector3i ind2sub_(int ind) const
  {
    // MY_ASSERT(InRange(ind));
    Eigen::Vector3i sub;
    sub.z() = ind / (size_.x() * size_.y());
    ind -= (sub.z() * size_.x() * size_.y());
    sub.y() = ind / size_.x();
    sub.x() = ind % size_.x();
    return sub;
  }

  // Math Helper functions
  /**
   * @brief Math Helper functions.
   * @param[in] x X value in the representation given by `const int& x`.
   * @return The result of `x == 0 ? 0 : x < 0 ? -1 : 1`.
   */
  int signum(const int& x)
  {
    return x == 0 ? 0 : x < 0 ? -1 : 1;
  }
  /**
   * @brief Compute the wrapped scalar value used by the grid traversal.
   * @param[in] value Value value in the representation given by `const double& value`.
   * @param[in] modulus Modulus value in the representation given by `const double& modulus`.
   * @return The result of `std::fmod(std::fmod(value, modulus) + modulus, modulus)`.
   */
  double mod(const double& value, const double& modulus)
  {
    return std::fmod(std::fmod(value, modulus) + modulus, modulus);
  }
  /**
   * @brief Compute the next integer-grid boundary crossing along a ray component.
   * @param[in] s S value in the representation given by `double s`.
   * @param[in] ds Ds value in the representation given by `double ds`.
   * @return The `double` result computed from the accepted input values.
   */
  double intbound(double s, double ds)
  {
    // Find the smallest positive t such that s+t*ds is an integer.
    if (ds < 0)
    {
      return intbound(-s, -ds);
    }
    else
    {
      s = mod(s, 1);
      // problem is now s+t*ds = 1
      return (1 - s) / ds;
    }
  }

};
}  // namespace grid_ns

#endif