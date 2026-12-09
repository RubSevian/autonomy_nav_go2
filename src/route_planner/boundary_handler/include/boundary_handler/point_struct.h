/**
 * @file point_struct.h
 * @brief Point struct interfaces, state and value helpers.
 */
#ifndef POINT_STRUCT_H
#define POINT_STRUCT_H

#include <math.h>
#include <vector>
#include <utility>
#include <iostream>
#include <stdlib.h>
#include <deque>
#include <unordered_map>
#include "Eigen/Core"
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/common/distances.h>
#include <boost/functional/hash.hpp>


typedef pcl::PointXYZI PCLPoint;
typedef pcl::PointCloud<PCLPoint> PointCloud;
typedef pcl::PointCloud<PCLPoint>::Ptr PointCloudPtr;

/**
 * @brief Cartesian point/vector value with planar and three-dimensional geometry operations.
 */
struct Point3D {
  float x, y, z;
  float intensity;
  Point3D() = default;
  /**
   * @brief Construct Point3D from the supplied dependencies and initial configuration.
   * @param[in] _x Unused by this implementation; retained by the declared interface.
   * @param[in] _y Unused by this implementation; retained by the declared interface.
   * @param[in] _z Unused by this implementation; retained by the declared interface.
   */
  Point3D(float _x, float _y, float _z):\
      x(_x), y(_y), z(_z), intensity(0) {}
  /**
   * @brief Construct Point3D from the supplied dependencies and initial configuration.
   * @param[in] _x Unused by this implementation; retained by the declared interface.
   * @param[in] _y Unused by this implementation; retained by the declared interface.
   * @param[in] _z Unused by this implementation; retained by the declared interface.
   * @param[in] _i Unused by this implementation; retained by the declared interface.
   */
  Point3D(float _x, float _y, float _z, float _i):\
      x(_x), y(_y), z(_z), intensity(_i) {}
  /**
   * @brief Construct Point3D from the supplied dependencies and initial configuration.
   * @param[in] vec Unused by this implementation; retained by the declared interface.
   */
  Point3D(Eigen::Vector3f vec):\
      x(vec(0)), y(vec(1)), z(vec(2)), intensity(0) {}
  /**
   * @brief Construct Point3D from the supplied dependencies and initial configuration.
   * @param[in] vec Unused by this implementation; retained by the declared interface.
   */
  Point3D(Eigen::Vector3d vec):\
      x(vec(0)), y(vec(1)), z(vec(2)), intensity(0) {}
  /**
   * @brief Construct Point3D from the supplied dependencies and initial configuration.
   * @param[in] pt Unused by this implementation; retained by the declared interface.
   */
  Point3D(PCLPoint pt):\
      x(pt.x), y(pt.y), z(pt.z), intensity(pt.intensity) {}

  /**
   * @brief Compare the represented values for equality.
   * @param[in] pt Pt exposing `x`, `y`, `z`.
   * @return The result of `x == pt.x && y == pt.y && z == pt.z`.
   */
  bool operator ==(const Point3D& pt) const
  {
      return x == pt.x && y == pt.y && z == pt.z;
  }

  /**
   * @brief Compare the represented values for inequality.
   * @param[in] pt Pt exposing `x`, `y`, `z`.
   * @return The result of `x != pt.x || y != pt.y || z != pt.z`.
   */
  bool operator !=(const Point3D& pt) const
  {
    return x != pt.x || y != pt.y || z != pt.z;
  }

  /**
   * @brief Apply the declared scalar, dot-product or matrix multiplication overload.
   * @param[in] pt Pt exposing `x`, `y`, `z`.
   * @return The result of `x * pt.x + y * pt.y + z * pt.z`.
   */
  float operator *(const Point3D& pt) const
  {
      return x * pt.x + y * pt.y + z * pt.z;
  }

  /**
   * @brief Apply the declared scalar, dot-product or matrix multiplication overload.
   * @param[in] factor Factor value in the representation given by `const float factor`.
   * @return The result of `Point3D(x*factor, y*factor, z*factor)`.
   */
  Point3D operator *(const float factor) const
  {
      return Point3D(x*factor, y*factor, z*factor);
  }

  /**
   * @brief Divide the represented components by the supplied scalar.
   * @param[in] factor Factor value in the representation given by `const float factor`.
   * @return The result of `Point3D(x/factor, y/factor, z/factor)`.
   */
  Point3D operator /(const float factor) const
  {
      return Point3D(x/factor, y/factor, z/factor);
  }

  /**
   * @brief Add the corresponding Cartesian components.
   * @param[in] pt Pt exposing `x`, `y`, `z`.
   * @return The result of `Point3D(x+pt.x, y+pt.y, z+pt.z)`.
   */
  Point3D operator +(const Point3D& pt) const
  {
      return Point3D(x+pt.x, y+pt.y, z+pt.z);
  }
  /**
   * @brief Subtract or negate the represented Cartesian components.
   * @param[in] pt Pt exposing `x`, `y`, `z`.
   * @return The result of `Point3D(x-pt.x, y-pt.y, z-pt.z)`.
   */
  template <typename Point>
  Point3D operator -(const Point& pt) const
  {
      return Point3D(x-pt.x, y-pt.y, z-pt.z);
  }
  /**
   * @brief Subtract or negate the represented Cartesian components.
   * @return The result of `Point3D(-x, -y, -z)`.
   */
  Point3D operator -() const
  {
      return Point3D(-x, -y, -z);
  }
  /**
   * @brief Read norm from the current stored state.
   * @return The result of `std::hypotf(x, std::hypotf(y,z))`.
   */
  float norm() const
  {
    return std::hypotf(x, std::hypotf(y,z));
  };

  /**
   * @brief Read norm flat from the current stored state.
   * @return The result of `std::hypotf(x, y)`.
   */
  float norm_flat() const
  {
    return std::hypotf(x, y);
  };

  /**
   * @brief Normalize the 3D components using the implemented zero-length handling.
   * @return The `Point3D` result computed from the accepted input values.
   */
  Point3D normalize() const 
  {
    const float n = std::hypotf(x, std::hypotf(y,z));
    if (n > 1e-7f) {
      return Point3D(x/n, y/n, z/n);
    } else {
      // DEBUG
      // ROS_WARN("Point3D: vector normalization fails, vector norm is too small.");
      return Point3D(0,0,0);
    }
  };

  /**
   * @brief Normalize the XY components using the implemented zero-length handling.
   * @return The `Point3D` result computed from the accepted input values.
   */
  Point3D normalize_flat() const 
  {
    const float n = std::hypotf(x, y);
    if (n > 1e-7f) {
      return Point3D(x/n, y/n, 0.0f);
    } else {
      // DEBUG
      // ROS_WARN("Point3D: flat vector normalization fails, vector norm is too small.");
      return Point3D(0,0,0);
    }
  };

  /**
   * @brief Compute the normalized three-dimensional dot product with the supplied vector.
   * @param[in] p P exposing `x`, `y`, `z`.
   * @return The `float` result computed from the accepted input values.
   */
  float norm_dot(Point3D p) const
  {
    const float n1 = std::hypotf(x, std::hypotf(y,z));
    const float n2 = std::hypotf(p.x, std::hypotf(p.y,p.z));
    if (n1 < 1e-7f || n2 < 1e-7f) {
      // DEBUG
      // ROS_WARN("Point3D: vector norm dot fails, vector norm is too small.");
      return 0.f;
    }
    const float dot_value = (x * p.x + y * p.y + z * p.z) / (n1 * n2);
    return std::min(std::max(-1.0f, dot_value), 1.0f);
  };

  /**
   * @brief Compute the normalized planar dot product with the supplied vector.
   * @param[in] p P exposing `x`, `y`.
   * @return The `float` result computed from the accepted input values.
   */
  float norm_flat_dot(Point3D p) const
  {
    const float n1 = std::hypotf(x, y);
    const float n2 = std::hypotf(p.x, p.y);
    if (n1 < 1e-7f || n2 < 1e-7f) {
      // DEBUG
      // ROS_WARN("Point3D: flat vector norm dot fails, vector norm is too small.");
      return 0.f;
    }
    const float dot_value = (x * p.x + y * p.y) / (n1 * n2);
    return std::min(std::max(-1.0f, dot_value), 1.0f);
  };

  /**
   * @brief Format the represented value for diagnostics.
   * @return The formatted or selected text value defined by this operation.
   */
  std::string ToString() const
  {
    return "x = " + std::to_string(x).substr(0,6) + "; " + 
           "y = " + std::to_string(y).substr(0,6) + "; " + 
           "z = " + std::to_string(z).substr(0,6) + " "; 
  };
  
  friend
  /**
   * @brief Apply the declared << operator to this value type.
   * @param os Os value in the representation given by `std::ostream& os`.
   * @param[in] p P exposing `ToString`.
   * @return Current `os` value.
   */
  std::ostream& operator<<(std::ostream& os, const Point3D& p)
  {
    os << "["<< p.ToString() << "] ";
    return os;
  }
};

/**
 * @brief Point hash state and value representation used by this component.
 */
struct point_hash
{
  /**
   * @brief Evaluate the comparison or hash functor for the supplied values.
   * @param[in] p P exposing `x`, `y`, `z`.
   * @return Current `seed` value.
   */
  std::size_t operator() (const Point3D& p) const
  {
    std::size_t seed = 0;
    boost::hash_combine(seed, p.x);
    boost::hash_combine(seed, p.y);
    boost::hash_combine(seed, p.z);
    return seed;
  }
};

/**
 * @brief Point comp state and value representation used by this component.
 */
struct point_comp
{
  /**
   * @brief Evaluate the comparison or hash functor for the supplied values.
   * @param[in] p1 P1 exposing `x`, `y`, `z`.
   * @param[in] p2 P2 exposing `x`, `y`, `z`.
   * @return The result of `p1.x == p2.x && p1.y == p2.y && p1.z == p2.z`.
   */
  bool operator()(const Point3D& p1, const Point3D& p2) const
  {
    return p1.x == p2.x && p1.y == p2.y && p1.z == p2.z;
  }
};

/**
 * @brief Intensity comp state and value representation used by this component.
 */
struct intensity_comp
{
  /**
   * @brief Evaluate the comparison or hash functor for the supplied values.
   * @param[in] p1 P1 exposing `intensity`.
   * @param[in] p2 P2 exposing `intensity`.
   * @return The result of `p1.intensity < p2.intensity`.
   */
  bool operator()(const Point3D& p1, const Point3D& p2) const
  {
    return p1.intensity < p2.intensity;
  }
};

#endif