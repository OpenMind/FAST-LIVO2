/*
Vendored (and trimmed) math helpers of rpg_vikit.
*/

#ifndef VIKIT_MATH_UTILS_H_
#define VIKIT_MATH_UTILS_H_

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace vk
{

using Eigen::Matrix3d;
using Eigen::Vector2d;
using Eigen::Vector3d;

inline Vector3d unproject2d(const Vector2d &v) { return Vector3d(v[0], v[1], 1.0); }

inline Vector2d project2d(const Vector3d &v) { return v.head<2>() / v[2]; }

inline Matrix3d skew(const Vector3d &v)
{
  Matrix3d v_sqew;
  v_sqew << 0, -v[2], v[1], v[2], 0, -v[0], -v[1], v[0], 0;
  return v_sqew;
}

/// Direct linear transform triangulation of a point seen from two frames.
inline Vector3d triangulateFeatureNonLin(const Matrix3d &R, const Vector3d &t, const Vector3d &feature1, const Vector3d &feature2)
{
  Vector3d f2 = R * feature2;
  Vector2d b;
  b[0] = t.dot(feature1);
  b[1] = t.dot(f2);
  Eigen::Matrix2d A;
  A(0, 0) = feature1.dot(feature1);
  A(1, 0) = feature1.dot(f2);
  A(0, 1) = -A(1, 0);
  A(1, 1) = -f2.dot(f2);
  Vector2d lambda = A.inverse() * b;
  Vector3d xm = lambda[0] * feature1;
  Vector3d xn = t + lambda[1] * f2;
  return (xm + xn) / 2.0;
}

inline double norm_max(const Eigen::VectorXd &v)
{
  double max = -1;
  for (int i = 0; i < v.size(); i++)
  {
    double abs = std::fabs(v[i]);
    if (abs > max) { max = abs; }
  }
  return max;
}

} // namespace vk

#endif // VIKIT_MATH_UTILS_H_
