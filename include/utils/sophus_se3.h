/*
Minimal replacement for the (ROS1-only) Sophus `SE3`/`SO3` classes that
FAST-LIVO2 used to pull in through `sophus/se3.h`.

Only the API surface actually exercised by FAST-LIVO2 is provided:
construction from (R, t) or (q, t), composition, inversion, action on a
point, and access to the rotation matrix / translation.
*/

#ifndef UTILS_SOPHUS_SE3_H
#define UTILS_SOPHUS_SE3_H

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace Sophus
{

class SO3
{
public:
  SO3() : R_(Eigen::Matrix3d::Identity()) {}
  explicit SO3(const Eigen::Matrix3d &R) : R_(R) {}
  explicit SO3(const Eigen::Quaterniond &q) : R_(q.normalized().toRotationMatrix()) {}

  inline const Eigen::Matrix3d &matrix() const { return R_; }
  inline Eigen::Matrix3d &matrix() { return R_; }
  inline Eigen::Quaterniond unit_quaternion() const { return Eigen::Quaterniond(R_); }

  inline SO3 inverse() const { return SO3(Eigen::Matrix3d(R_.transpose())); }
  inline SO3 operator*(const SO3 &other) const { return SO3(Eigen::Matrix3d(R_ * other.R_)); }
  inline Eigen::Vector3d operator*(const Eigen::Vector3d &p) const { return R_ * p; }

private:
  Eigen::Matrix3d R_;
};

class SE3
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  SE3() : R_(Eigen::Matrix3d::Identity()), t_(Eigen::Vector3d::Zero()) {}
  SE3(const Eigen::Matrix3d &R, const Eigen::Vector3d &t) : R_(R), t_(t) {}
  SE3(const Eigen::Quaterniond &q, const Eigen::Vector3d &t) : R_(q.normalized().toRotationMatrix()), t_(t) {}
  SE3(const SO3 &so3, const Eigen::Vector3d &t) : R_(so3.matrix()), t_(t) {}

  inline const Eigen::Matrix3d &rotation_matrix() const { return R_; }
  inline const Eigen::Vector3d &translation() const { return t_; }
  inline Eigen::Vector3d &translation() { return t_; }
  inline SO3 so3() const { return SO3(R_); }
  inline Eigen::Quaterniond unit_quaternion() const { return Eigen::Quaterniond(R_); }

  inline Eigen::Matrix4d matrix() const
  {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = R_;
    T.block<3, 1>(0, 3) = t_;
    return T;
  }

  inline SE3 inverse() const
  {
    const Eigen::Matrix3d Rinv = R_.transpose();
    return SE3(Rinv, Eigen::Vector3d(-(Rinv * t_)));
  }

  inline SE3 operator*(const SE3 &other) const { return SE3(Eigen::Matrix3d(R_ * other.R_), Eigen::Vector3d(R_ * other.t_ + t_)); }

  inline Eigen::Vector3d operator*(const Eigen::Vector3d &p) const { return R_ * p + t_; }

  inline SE3 &operator*=(const SE3 &other)
  {
    *this = *this * other;
    return *this;
  }

private:
  Eigen::Matrix3d R_;
  Eigen::Vector3d t_;
};

} // namespace Sophus

#endif // UTILS_SOPHUS_SE3_H
